#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <HardwareTimer.h>
#include "codec2.h"
#include "audio.h"
#include "radio_init.h"

// --- ПРОТОТИПЫ ---
void onDio1Interrupt(void); 
void rxPwmISR(void);
void handleVoiceTransmit(void);
void processIncomingPacketFromISR(void); 
void initHardwareAdcTimerDriven(void);
void processAdcBlock(uint16_t* sourcePtr);

// --- ГЛОБАЛЬНЫЕ ОБЪЕКТЫ ---
HardwareTimer *pwmTimer = NULL;
struct CODEC2 *c2 = NULL;
int samplesPerFrame = 0;
int bytesPerFrame = 0;
int packetSize = 0;

int16_t*  audioBuffer = NULL;    
uint8_t*  txPacketBuffer = NULL; 
uint8_t*  rxPacketBuffer = NULL; 

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

volatile uint16_t adcBuffer[ADC_BUFFER_SIZE];
volatile int adcIndex = 0;
volatile bool dmaReady = false;
volatile uint32_t dmaIrqCount = 0;

// ============================================
// DMA СЧЁТЧИКИ
// ============================================
volatile uint32_t dmaHalfPending = 0;
volatile uint32_t dmaFullPending = 0;
volatile uint32_t dmaLost = 0;

volatile bool radioActionDone = false; 
volatile bool radioActionInProgress = false; 

Module* radioModule = new Module(PIN_NSS, PIN_DIO1, PIN_NRST, PIN_BUSY);
LLCC68 radio = radioModule; 

bool radioReady = false;
bool isTransmitting = false;

float currentRssi = -120.0;
float lastPacketRssi = -120.0;
uint32_t rssiReadCount = 0;

volatile uint32_t framesEncoded = 0;
volatile uint32_t packetsSent = 0;
volatile uint32_t adcReadCount = 0;
uint32_t lastDebugPrint = 0;

volatile uint32_t rxPacketsReceived = 0;
volatile uint32_t rxPacketsFailed = 0;
volatile uint32_t lastPacketTime = 0;
volatile uint32_t rxIntervalMax = 0;
volatile uint32_t rxIntervalMin = 99999;
volatile uint32_t bufferEmptyEvents = 0;

// ============================================
// ДИАГНОСТИЧЕСКИЕ СЧЁТЧИКИ
// ============================================
volatile uint32_t dmaHalfCnt = 0;
volatile uint32_t dmaFullCnt = 0;
volatile uint32_t txPacketCnt = 0;
volatile uint32_t txPacketLost = 0;
volatile uint32_t rxUnderrunCnt = 0;
volatile uint32_t rxOverrunCnt = 0;

// ============================================
// RX БУФЕР (БЕЗ ПОРОГА ЗАПУСКА!)
// ============================================
#define RX_RING_SIZE 2560

int16_t rxRingBuffer[RX_RING_SIZE];
volatile int rxWriteIdx = 0;
volatile int rxReadIdx = 0;
volatile int rxBufferedSamples = 0;
HardwareTimer *rxPwmTimer8k = NULL;

// ============================================
// ВЕКТОР ПРЕРЫВАНИЯ DMA
// ============================================
extern "C" void DMA2_Stream0_IRQHandler(void) {
    HAL_DMA_IRQHandler(&hdma_adc1);
}

// ============================================
// ISR — ТОЛЬКО СЧЁТЧИКИ!
// ============================================
extern "C" void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc) {
    if (hadc->Instance == ADC1) {
        if (isTransmitting) {
            dmaHalfPending++;
            dmaHalfCnt++;
        }
        dmaIrqCount++;
    }
}

extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    if (hadc->Instance == ADC1) {
        if (isTransmitting) {
            dmaFullPending++;
            dmaFullCnt++;
        }
        dmaIrqCount++;
    }
}

// ============================================
// ПРЕРЫВАНИЕ DIO1
// ============================================
void onDio1Interrupt(void) {
    radioActionDone = true; 
}

// ============================================
// ШИМ ВЫВОД — НИКОГДА НЕ ОСТАНАВЛИВАЕТСЯ!
// ============================================
void rxPwmISR(void) {
    if (!isTransmitting) {
        int32_t sample = 0;  // Тишина по умолчанию
        
        if (rxBufferedSamples > 0) {
            sample = rxRingBuffer[rxReadIdx];
            rxReadIdx = (rxReadIdx + 1) % RX_RING_SIZE;
            rxBufferedSamples--;
        } else {
            bufferEmptyEvents++;
        }
        
        // ВСЕГДА выводим на PWM
        int32_t v = (int32_t)sample + 32768;
        if (v < 0) v = 0;
        if (v > 65535) v = 65535;
        TIM1->CCR1 = ((uint32_t)v * (TIM1->ARR + 1)) >> 16;
    }
}

// ============================================
// ИНИЦИАЛИЗАЦИЯ АЦП
// ============================================
void initHardwareAdcTimerDriven() {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    __HAL_RCC_DMA2_CLK_ENABLE();
    hdma_adc1.Instance = DMA2_Stream0;
    hdma_adc1.Init.Channel = DMA_CHANNEL_0;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR;
    hdma_adc1.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    hdma_adc1.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_adc1);

    __HAL_RCC_ADC1_CLK_ENABLE();
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = DISABLE; 
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING; 
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;       
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    HAL_ADC_Init(&hadc1);

    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = ADC_CHANNEL_9; 
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

    HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adcBuffer, ADC_BUFFER_SIZE);

    HardwareTimer *adcTimer = new HardwareTimer(TIM3);
    adcTimer->setOverflow(8000, HERTZ_FORMAT);
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(adcTimer->getHandle(), &sMasterConfig);
    adcTimer->resume();
}

// ============================================
// ОБРАБОТКА БЛОКА АЦП
// ============================================
void processAdcBlock(uint16_t* sourcePtr) {
    if (sourcePtr == NULL) return;
    
    static int32_t dcOffset = 1800; 
    static int txFrameCounter = 0;
    
    for (int i = 0; i < samplesPerFrame; i++) {
        uint16_t rawAdc = sourcePtr[i];
        
        dcOffset = (dcOffset * 15 + rawAdc) / 16; 

        int32_t sample32 = ((int32_t)rawAdc - dcOffset) * 12; 
        
        if (sample32 > 32767)  sample32 = 32767;
        if (sample32 < -32768) sample32 = -32768;
        
        audioBuffer[i] = (int16_t)sample32;
        adcReadCount++;
    }

    framesEncoded++;

    uint8_t* dest = txPacketBuffer + (txFrameCounter * bytesPerFrame);
    codec2_encode(c2, dest, audioBuffer);
    txFrameCounter++;

    if (txFrameCounter >= FRAMES_PER_PACKET) {
        txFrameCounter = 0;
        
        if (!radioActionInProgress) {
            radioActionInProgress = true;
            int state = radio.startTransmit(txPacketBuffer, packetSize);
            if (state == RADIOLIB_ERR_NONE) {
                packetsSent++;
                txPacketCnt++;
            } else {
                radioActionInProgress = false;
                txPacketLost++;
                Serial.print("[TX_ERR] ");
                Serial.println(state);
            }
        } else {
            txPacketLost++;
            if (txPacketLost % 20 == 0) {
                Serial.print("[TX_BUSY] ");
                Serial.println(txPacketLost);
            }
        }
    }
}

// ============================================
// ПЕРЕДАЧА (С ОБРАБОТКОЙ ВСЕХ БЛОКОВ)
// ============================================
void handleVoiceTransmit() {
    // Обрабатываем все накопившиеся half блоки
    while (dmaHalfPending > 0) {
        dmaHalfPending--;
        processAdcBlock((uint16_t*)&adcBuffer[0]);
    }
    
    // Обрабатываем все накопившиеся full блоки
    while (dmaFullPending > 0) {
        dmaFullPending--;
        processAdcBlock((uint16_t*)&adcBuffer[ADC_BUFFER_SIZE / 2]);
    }
    
    // Защита от переполнения счётчиков
    if (dmaHalfPending > 10) {
        dmaLost += dmaHalfPending;
        dmaHalfPending = 5;
    }
    if (dmaFullPending > 10) {
        dmaLost += dmaFullPending;
        dmaFullPending = 5;
    }
}

// ============================================
// ДИАГНОСТИКА
// ============================================
void printDiag() {
    Serial.println("\n=== DIAG ===");
    Serial.print("DMA half:");
    Serial.print(dmaHalfCnt);
    Serial.print(" full:");
    Serial.print(dmaFullCnt);
    Serial.print(" lost:");
    Serial.print(dmaLost);
    Serial.print(" | TX:");
    Serial.print(txPacketCnt);
    Serial.print(" lost:");
    Serial.println(txPacketLost);
    Serial.print("RX:");
    Serial.print(rxPacketsReceived);
    Serial.print(" err:");
    Serial.print(rxPacketsFailed);
    Serial.print(" FIFO:");
    Serial.print(rxBufferedSamples);
    Serial.print("/");
    Serial.print(RX_RING_SIZE);
    Serial.print(" underrun:");
    Serial.println(rxUnderrunCnt);
    Serial.println("============");
}

// ============================================
// ПРИЕМ
// ============================================
void processIncomingPacketFromISR() {
    uint32_t now = millis();
    uint32_t interval = now - lastPacketTime;
    lastPacketTime = now;
    
    if (rxPacketsReceived > 0) {
        if (interval > rxIntervalMax) rxIntervalMax = interval;
        if (interval < rxIntervalMin) rxIntervalMin = interval;
    }

    int state = radio.readData(rxPacketBuffer, packetSize);

    if (state == RADIOLIB_ERR_NONE) {
        rxPacketsReceived++;
        lastPacketRssi = radio.getRSSI();
        
        for (int f = 0; f < FRAMES_PER_PACKET; f++) {
            uint8_t* framePtr = rxPacketBuffer + (f * bytesPerFrame);
            codec2_decode(c2, audioBuffer, framePtr);

            for (int i = 0; i < samplesPerFrame; i++) {
                if (rxBufferedSamples < RX_RING_SIZE) {
                    rxRingBuffer[rxWriteIdx] = audioBuffer[i];
                    rxWriteIdx = (rxWriteIdx + 1) % RX_RING_SIZE;
                    rxBufferedSamples++;
                } else {
                    rxOverrunCnt++;
                }
            }
        }
        
        // Диагностика: каждые 10 пакетов
        if (rxPacketsReceived % 10 == 0) {
            Serial.print("[RX] ");
            Serial.print(rxPacketsReceived);
            Serial.print(" | RSSI:");
            Serial.print(lastPacketRssi, 1);
            Serial.print(" | FIFO:");
            Serial.println(rxBufferedSamples);
        }

    } else {
        rxPacketsFailed++;
        if (rxPacketsFailed % 5 == 0) {
            Serial.print("[RX_ERR] ");
            Serial.println(state);
        }
    }
    
    setTxenRxen(false, true);
    radio.startReceive();
}

// ============================================
// SETUP
// ============================================
void setup() {
    pinMode(PIN_LED, OUTPUT);
    Serial.begin(115200);
    
    pinMode(PIN_PTT, INPUT_PULLUP);
    digitalWrite(PIN_LED, HIGH);

    initAudioCodec();
    initHardwareAdcTimerDriven();
    initRadioHardware();

    if (radioReady) {
        radio.setDio1Action(onDio1Interrupt);
        HAL_NVIC_SetPriority(EXTI0_IRQn, 3, 0);
        HAL_NVIC_EnableIRQ(EXTI0_IRQn);
    }

    rxPwmTimer8k = new HardwareTimer(TIM2);
    rxPwmTimer8k->setOverflow(8000, HERTZ_FORMAT);
    rxPwmTimer8k->attachInterrupt(rxPwmISR);
    rxPwmTimer8k->resume();

    HAL_NVIC_SetPriority(TIM2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    
    Serial.println("\n=== SYSTEM READY ===");
}

// ============================================
// LOOP
// ============================================
void loop() {
    bool pttPressed = (digitalRead(PIN_PTT) == LOW);

    if (pttPressed && !isTransmitting) {
        isTransmitting = true;
        digitalWrite(PIN_LED, LOW); 
        
        framesEncoded = 0;
        packetsSent = 0;
        adcReadCount = 0;
        dmaIrqCount = 0;
        
        dmaHalfPending = 0;
        dmaFullPending = 0;
        dmaLost = 0;
        
        dmaHalfCnt = 0;
        dmaFullCnt = 0;

        rxWriteIdx = 0;
        rxReadIdx = 0;
        rxBufferedSamples = 0;

        rxPacketsReceived = 0;
        rxPacketsFailed = 0;
        rxIntervalMax = 0;
        rxIntervalMin = 99999;
        bufferEmptyEvents = 0;
        rxUnderrunCnt = 0;
        rxOverrunCnt = 0;

        radioActionDone = false; 
        radioActionInProgress = false; 

        setTxenRxen(true, false);
        delayMicroseconds(50);
    } 
    else if (!pttPressed && isTransmitting) {
        isTransmitting = false;
        digitalWrite(PIN_LED, HIGH); 

        radio.standby();
        radio.finishTransmit();
        
        radioActionDone = false;
        radioActionInProgress = false;

        setTxenRxen(false, true);
        radio.startReceive();

        printDiag();
    }

    if (radioActionDone) {
        radioActionDone = false; 
        
        if (isTransmitting) {
            radioActionInProgress = false; 
        } else {
            processIncomingPacketFromISR(); 
        }
    }

    if (isTransmitting) {
        handleVoiceTransmit(); 
    }
}


 #ifndef AUDIO_H
#define AUDIO_H

#include <Arduino.h>
#include <HardwareTimer.h>
#include "codec2.h"
#include "stm32f4xx_hal.h"

// ==================== ПИНЫ АУДИО ====================
#define MIC_PIN         PB1
#define AUDIO_OUT_PIN   PA8

// 🔧 ВЫБЕРИТЕ РЕЖИМ: 700, 1300, 2400 или 3200
#define CODEC2_MODE CODEC2_MODE_1300

// ЖЕСТКАЯ ФИКСАЦИЯ: 2 кадра = 40 мс звука
#define FRAMES_PER_PACKET 2
// ==================== БУФЕРЫ ПЕРИФЕРИИ ====================
#define ADC_BUFFER_SIZE 640

// ==================== РАЗМЕРЫ КАДРОВ ДЛЯ CODEC2 ====================
#define CODEC2_BYTES_PER_FRAME_700   4   
#define CODEC2_BYTES_PER_FRAME_1300  7
#define CODEC2_BYTES_PER_FRAME_2400  12
#define CODEC2_BYTES_PER_FRAME_3200  16

inline int getCodec2BytesPerFrame(int mode) {
    switch(mode) {
        case CODEC2_MODE_700:  return CODEC2_BYTES_PER_FRAME_700; 
        case CODEC2_MODE_1300: return CODEC2_BYTES_PER_FRAME_1300;
        case CODEC2_MODE_2400: return CODEC2_BYTES_PER_FRAME_2400;
        case CODEC2_MODE_3200: return CODEC2_BYTES_PER_FRAME_3200;
        default: return 0;
    }
}

// ==================== ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ (extern) ====================
extern HardwareTimer *pwmTimer;
extern struct CODEC2 *c2;
extern int samplesPerFrame;
extern int bytesPerFrame;
extern int packetSize;           

extern int16_t*  audioBuffer;    
extern uint8_t*  txPacketBuffer; 
extern uint8_t*  rxPacketBuffer; 

extern volatile uint16_t adcBuffer[ADC_BUFFER_SIZE];
extern volatile int adcIndex;
extern volatile bool dmaReady;
extern volatile uint32_t dmaIrqCount;

extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;

// ==================== PWM ВЫВОД ЗВУКА ====================
inline void initAudioOut() {
    Serial.println(F("    [PWM] Start..."));
    pinMode(AUDIO_OUT_PIN, OUTPUT);
    pwmTimer = new HardwareTimer(TIM1);
    pwmTimer->setMode(1, TIMER_OUTPUT_COMPARE_PWM1, AUDIO_OUT_PIN);
    
    // ✅ ПРАВИЛЬНАЯ НАСТРОЙКА PWM
    // 200 кГц несущая, 16-битная точность
    pwmTimer->setOverflow(200000, HERTZ_FORMAT);
    pwmTimer->setCaptureCompare(1, 0, PERCENT_COMPARE_FORMAT);
    pwmTimer->resume();
    Serial.println(F("    [PWM] OK"));
}

inline void audioOutWrite(uint8_t pwmValue) {
    if (pwmTimer == NULL) return;
    if (pwmValue > 100) pwmValue = 100;
    pwmTimer->setCaptureCompare(1, pwmValue, PERCENT_COMPARE_FORMAT);
}

// ==================== ИНИЦИАЛИЗАЦИЯ КОДЕКА ====================
inline void initAudioCodec() {
    Serial.println(F("\n[initAudioCodec] START"));
    
    Serial.print(F("  Codec2 create..."));
    c2 = codec2_create(CODEC2_MODE);
    if (!c2) {
        Serial.println(F(" FAIL"));
        return;
    }
    Serial.println(F(" OK"));
    
    samplesPerFrame = codec2_samples_per_frame(c2);
    bytesPerFrame = getCodec2BytesPerFrame(CODEC2_MODE);
    packetSize = bytesPerFrame * FRAMES_PER_PACKET;

    Serial.print(F("    samplesPerFrame: ")); Serial.println(samplesPerFrame);
    Serial.print(F("    bytesPerFrame: ")); Serial.println(bytesPerFrame);
    Serial.print(F("    packetSize: ")); Serial.println(packetSize);
    Serial.print(F("    FRAMES_PER_PACKET: ")); Serial.println(FRAMES_PER_PACKET);

    Serial.print(F("  malloc buffers..."));
    audioBuffer = (int16_t*)malloc(samplesPerFrame * sizeof(int16_t));
    txPacketBuffer = (uint8_t*)malloc(packetSize);
    rxPacketBuffer = (uint8_t*)malloc(packetSize);
    if (audioBuffer && txPacketBuffer && rxPacketBuffer) {
        Serial.println(F(" OK"));
    } else {
        Serial.println(F(" FAIL"));
        return;
    }
    
    Serial.print(F("  Init PWM..."));
    initAudioOut();
    
    Serial.println(F("[initAudioCodec] END"));
}

#endif


#ifndef RADIO_INIT_H
#define RADIO_INIT_H

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <math.h>

#define PIN_NSS     PA4
#define PIN_SCK     PA5
#define PIN_MOSI    PA7
#define PIN_MISO    PA6
#define PIN_BUSY    PA1
#define PIN_DIO1    PB0
#define PIN_NRST    PA2
#define PIN_TXEN    PB10
#define PIN_RXEN    PA0
#define PIN_PTT     PA3
#define PIN_LED     PC13

// ==================== ВЫБОР СКОРОСТИ (x10) ====================
// Раскомментируй нужную строку:
// #define RADIO_BITRATE_KBPSx10  24   // 2.4 кбит/с
//#define RADIO_BITRATE_KBPSx10  48   // 4.8 кбит/с
// #define RADIO_BITRATE_KBPSx10  96   // 9.6 кбит/с
// #define RADIO_BITRATE_KBPSx10  192  // 19.2 кбит/с
 #define RADIO_BITRATE_KBPSx10  384  // 38.4 кбит/с
// #define RADIO_BITRATE_KBPSx10  500  // 50.0 кбит/с

// ==================== ПАРАМЕТРЫ ДЛЯ КАЖДОЙ СКОРОСТИ ====================
#if RADIO_BITRATE_KBPSx10 == 24
    #define RADIO_BITRATE_KBPS  2.4
    #define RADIO_DEVIATION_KHZ  2.4
    #define RADIO_RX_BANDWIDTH   9.7
    #define RADIO_PREAMBLE_LENGTH 16
    #define RADIO_SHAPING        RADIOLIB_SHAPING_NONE

#elif RADIO_BITRATE_KBPSx10 == 48
    #define RADIO_BITRATE_KBPS  4.8
    #define RADIO_DEVIATION_KHZ  4.8
    #define RADIO_RX_BANDWIDTH   14.6
    #define RADIO_PREAMBLE_LENGTH 16
    #define RADIO_SHAPING        RADIOLIB_SHAPING_0_5

#elif RADIO_BITRATE_KBPSx10 == 96
    #define RADIO_BITRATE_KBPS  9.6
    #define RADIO_DEVIATION_KHZ  4.8
    #define RADIO_RX_BANDWIDTH   19.5
    #define RADIO_PREAMBLE_LENGTH 16
    #define RADIO_SHAPING        RADIOLIB_SHAPING_0_5

#elif RADIO_BITRATE_KBPSx10 == 192
    #define RADIO_BITRATE_KBPS  19.2
    #define RADIO_DEVIATION_KHZ  9.6
    #define RADIO_RX_BANDWIDTH   39.0
    #define RADIO_PREAMBLE_LENGTH 16
    #define RADIO_SHAPING        RADIOLIB_SHAPING_0_5

#elif RADIO_BITRATE_KBPSx10 == 384
    #define RADIO_BITRATE_KBPS  38.4
    #define RADIO_DEVIATION_KHZ  19.2
    #define RADIO_RX_BANDWIDTH   78.2
    #define RADIO_PREAMBLE_LENGTH 16
    #define RADIO_SHAPING        RADIOLIB_SHAPING_0_5

#elif RADIO_BITRATE_KBPSx10 == 500
    #define RADIO_BITRATE_KBPS  50.0
    #define RADIO_DEVIATION_KHZ  25.0
    #define RADIO_RX_BANDWIDTH   156.2
    #define RADIO_PREAMBLE_LENGTH 16
    #define RADIO_SHAPING        RADIOLIB_SHAPING_0_5

#else
    #error "Unsupported RADIO_BITRATE_KBPSx10! Use 24, 48, 96, 192, 384 or 500"
#endif

// ==================== ОБЩИЕ ПАРАМЕТРЫ ====================
#define RADIO_FREQ_MHZ      433.900
#define RADIO_POWER_DBM     22

// ==================== ГЛОБАЛЬНЫЕ ПЕРЕМЕННЫЕ ====================
extern LLCC68 radio;
extern bool radioReady;
extern float currentRssi;
extern float lastPacketRssi;
extern uint32_t rssiReadCount;
extern int packetSize;

// ==================== АВТОМАТИЧЕСКИЙ РАСЧЕТ TX_WAIT ====================
#define RADIO_TX_WAIT_US(packetSize) ((((packetSize * 8) / RADIO_BITRATE_KBPS) * 1000) * 2)

// ==================== ФУНКЦИИ ====================
inline bool waitBusy(uint32_t timeout) {
    uint32_t start = millis();
    while (digitalRead(PIN_BUSY)) {
        if (millis() - start > timeout) return false;
        delayMicroseconds(1);
    }
    return true;
}

inline float readRSSI_SPI() {
    uint8_t buf;
    if (!waitBusy(100)) return currentRssi;
    
    digitalWrite(PIN_NSS, LOW);
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
    SPI.transfer(0x1D);
    buf = SPI.transfer(0x00);
    buf = SPI.transfer(0x00);
    SPI.endTransaction();
    digitalWrite(PIN_NSS, HIGH);
    
    float rssi = -((float)buf) / 2.0;
    if (rssi < -130 || rssi > -10) return currentRssi;
    
    rssiReadCount++;
    if (rssiReadCount < 5) {
        currentRssi = rssi;
    } else {
        currentRssi = currentRssi * 0.7 + rssi * 0.3;
    }
    return currentRssi;
}

inline void setTxenRxen(bool txen, bool rxen) {
    digitalWrite(PIN_TXEN, txen ? HIGH : LOW);
    digitalWrite(PIN_RXEN, rxen ? HIGH : LOW);
    delayMicroseconds(50);
}

inline void initRadioHardware() {
    Serial.println(F("\n=== GFSK RADIO INIT (MANUAL CONFIG) ==="));
    Serial.print(F("  Bitrate: ")); Serial.print(RADIO_BITRATE_KBPS); Serial.println(F(" kbps"));
    Serial.print(F("  Deviation: ")); Serial.print(RADIO_DEVIATION_KHZ); Serial.println(F(" kHz"));
    Serial.print(F("  Bandwidth: ")); Serial.print(RADIO_RX_BANDWIDTH); Serial.println(F(" kHz"));
    Serial.print(F("  Preamble: ")); Serial.println(RADIO_PREAMBLE_LENGTH);
    Serial.print(F("  Shaping: ")); 
    #if RADIO_SHAPING == RADIOLIB_SHAPING_NONE
        Serial.println(F("NONE"));
    #else
        Serial.println(F("0.5"));
    #endif
    
    pinMode(PIN_TXEN, OUTPUT);
    pinMode(PIN_RXEN, OUTPUT);
    setTxenRxen(false, true);
    
    pinMode(PIN_NSS, OUTPUT);
    digitalWrite(PIN_NSS, HIGH);
    pinMode(PIN_BUSY, INPUT);
    pinMode(PIN_DIO1, INPUT);
    pinMode(PIN_NRST, OUTPUT);
    digitalWrite(PIN_NRST, HIGH);
    
    SPI.begin();
    Serial.println(F("[RADIO] SPI started"));
    
    int state = radio.beginFSK();
    if (state != RADIOLIB_ERR_NONE) {
        Serial.print(F("[RADIO] ERROR: beginFSK failed: "));
        Serial.println(state);
        radioReady = false;
        return;
    }
    Serial.println(F("[RADIO] beginFSK OK"));
    
    radio.calibrateImage(RADIO_FREQ_MHZ);
    radio.setDio2AsRfSwitch(true);
    radio.setRegulatorDCDC();
    radio.setCurrentLimit(140.0);
    
    radio.setFrequency(RADIO_FREQ_MHZ);
    
    int s;
    s = radio.setBitRate(RADIO_BITRATE_KBPS);
    Serial.print(F("  setBitRate: ")); Serial.println(s);
    
    s = radio.setFrequencyDeviation(RADIO_DEVIATION_KHZ);
    Serial.print(F("  setDeviation: ")); Serial.println(s);
    
    s = radio.setRxBandwidth(RADIO_RX_BANDWIDTH);
    Serial.print(F("  setRxBandwidth: ")); Serial.println(s);
    
    s = radio.setDataShaping(RADIO_SHAPING);
    Serial.print(F("  setShaping: ")); Serial.println(s);
    
    s = radio.setPreambleLength(RADIO_PREAMBLE_LENGTH);
    Serial.print(F("  setPreamble: ")); Serial.println(s);
    
    uint8_t syncWord[] = {0x12, 0xAD, 0x2B};
    radio.setSyncWord(syncWord, sizeof(syncWord));
    radio.setOutputPower(RADIO_POWER_DBM);
    radio.setCRC(2);
    
    state = radio.startReceive();
    if (state == RADIOLIB_ERR_NONE) {
        radioReady = true;
        Serial.println(F("=== GFSK INIT SUCCESS ===\n"));
    } else {
        Serial.print(F("startReceive FAILED: "));
        Serial.println(state);
        radioReady = false;
    }
    
    delay(100);
    currentRssi = readRSSI_SPI();
}

#endif
