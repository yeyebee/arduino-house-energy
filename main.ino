#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_NeoPixel.h>

// =========================
// 핀 & 픽셀 수 정의
// =========================

// 센서 핀
#define PIN_SOLAR_1   A0
#define PIN_SOLAR_2   A1
#define PIN_WIND_1    A2
#define PIN_WIND_2    A3

// 버튼 핀
#define PIN_BTN_MODE  4
#define PIN_BTN_MANUAL_GEN  3   // D3 - 수동 발전 버튼

// 부하 LED 핀
#define PIN_LED_1     13   // 1단계 부하
#define PIN_LED_2     12
#define PIN_LED_3     11
#define PIN_LED_4     10   // 2단계 추가 부하
#define PIN_LED_5      9

// 네오픽셀 스트립
#define PIN_RED_STRIP      5   // D5 - RED   (3 pixels)
#define PIN_GREEN_STRIP   6   // D6 - GREEN (5 pixels)  : A3 -> D8(0)
#define PIN_BLUE_STRIP    7   // D7 - BLUE  (5 pixels)  : A2 -> D8(7)
#define PIN_YELLOW_STRIP  8   // D8 - YEL   (23 pixels) : 0=from D6, 7=from D7, 22=HOUSE

#define NUM_RED_PIXELS      3   // D5
#define NUM_GREEN_PIXELS    5   // D6
#define NUM_BLUE_PIXELS     5   // D7
#define NUM_YELLOW_PIXELS  23   // D8

// =========================
// LCD 객체
// =========================
LiquidCrystal_I2C lcd(0x27, 16, 2);

// =========================
// 네오픽셀 객체
// =========================
Adafruit_NeoPixel stripRed    (NUM_RED_PIXELS,     PIN_RED_STRIP,    NEO_GRB + NEO_KHZ800);
Adafruit_NeoPixel stripGreen  (NUM_GREEN_PIXELS,  PIN_GREEN_STRIP,  NEO_GRB + NEO_KHZ800);
Adafruit_NeoPixel stripBlue   (NUM_BLUE_PIXELS,   PIN_BLUE_STRIP,   NEO_GRB + NEO_KHZ800);
Adafruit_NeoPixel stripYellow (NUM_YELLOW_PIXELS, PIN_YELLOW_STRIP, NEO_GRB + NEO_KHZ800);

// =========================
// 경로 설정
// =========================

// A3 경로 길이: D6(5) + D8(23) = 28
const int LEN_A3_PATH = 28;

// A2 경로 길이: D7(5) + D8(16개: index7~22) = 21
const int LEN_A2_PATH = 21;

// 둘 다 존재할 때 D8의 index 7에서 만나도록 A2 출발 오프셋
const int A2_START_FRAME = 7;

// 수동 발전 경로: D5(3) + D8(17~22: 6개) = 9
const int LEN_MANUAL_PATH = 9;

// =========================
// 발전/부하 상태 플래그
// =========================
bool solarActive  = false;  // A0/A1 중 하나라도 발전
bool windA2Active = false;  // A2 발전
bool windA3Active = false;  // A3 발전
bool manualGenActive = false;  // D3 수동 발전 활성
bool loadActive   = false;  // 부하 LED ON

// =========================
// 테스트 모드 (시리얼 커맨드로 강제 설정)
// =========================
bool testMode = false;  // 테스트 모드 활성화 여부

// =========================
// 에너지 관리 시스템
// =========================
float storedEnergy = 0.0f;        // 누적 에너지 (0~2000), 부팅 시 1000으로 시작 (테스트용)
const float ENERGY_MAX = 2000.0f;
const float ENERGY_UPDATE_INTERVAL_MS = 200.0f;  // 200ms마다 업데이트
unsigned long lastEnergyUpdate = 0;

// 발전/소모량 (스케일된 값 기반)
// 모두 발전 시(태양+풍력A2+풍력A3, 각 100) 최대 발전량이 LED 2층 소모량보다 작아야 함
// 최대 발전량 = (100+100+100) * GEN_RATE_SCALE < 2.0
// 따라서 GEN_RATE_SCALE < 2.0/300 = 0.0067
const float GEN_RATE_SCALE = 0.005f; // 스케일 값(0~100)을 에너지 증가율로 변환 (에너지/초)
const float CONSUME_RATE_L1 = 1.0f;  // L1 소모량 (에너지/초) - 1초에 -1
const float CONSUME_RATE_L2 = 2.0f;  // L2 소모량 (에너지/초) - 1초에 -2

// LCD 업데이트
unsigned long lastLcdUpdate = 0;
const unsigned long LCD_UPDATE_INTERVAL = 1000; // 1000ms마다 LCD 업데이트

// =========================
// 부하 모드
// =========================
enum LoadMode {
  LOAD_OFF = 0,
  LOAD_L1  = 1,  // 1단계 부하 (D13,12,11)
  LOAD_L2  = 2   // 2단계 부하 (D13~9)
};

LoadMode loadMode = LOAD_OFF;

// =========================
// 버튼 디바운스
// =========================
bool lastButtonState = HIGH;
bool buttonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 50;  // ms

// 수동 발전 버튼 (D3)
bool lastManualGenButtonState = HIGH;
bool manualGenButtonState = HIGH;
unsigned long lastManualGenDebounceTime = 0;
unsigned long lastManualGenClickTime = 0;  // 마지막 클릭 시간
const unsigned long MANUAL_GEN_TIMEOUT = 1350;  // 1.35초 (3번 애니메이션 후 비활성화)
const float MANUAL_GEN_ENERGY_PER_CLICK = 2.0f;  // 클릭 당 에너지 증가량 (감소)
float manualGenScaled = 50.0f;  // 수동 발전 스케일 값 (고정, 센서와 동일 레벨)

// =========================
// 센서 필터링 (house2.ino 스타일)
// =========================
float solarHistory[5] = {0};
float wind1History[5] = {0};  // A2 개별 필터링
float wind2History[5] = {0};  // A3 개별 필터링
uint8_t historyIndex = 0;

// 센서 임계값
const float THRESHOLD_MIN_SOLAR = 10.0f;  // 태양광 최소 발전값 (스케일드 값)
const float THRESHOLD_MIN_WIND = 18.0f;    // 풍력 최소 발전값 (스케일드 값)

// =========================
// 풍력 패킷 애니메이션 상태
// =========================
enum WindScenario {
  WIND_A3_ONLY = 0,
  WIND_A2_ONLY = 1,
  WIND_BOTH    = 2,
  MANUAL_ONLY  = 3,
  WIND_A3_MANUAL = 4,  // A3 + MANUAL
  WIND_A2_MANUAL = 5,  // A2 + MANUAL
  WIND_BOTH_MANUAL = 6 // A2 + A3 + MANUAL
};

struct WindAnimState {
  bool         running;     // 현재 패킷 진행 중?
  WindScenario scenario;    // A2/A3/both 중 어떤 패킷인가
  int          frame;       // 0,1,2,... 프레임 카운터
};

WindAnimState windAnim = { false, WIND_A3_ONLY, 0 };

// =========================
// 애니메이션 타이밍
// =========================
unsigned long lastWindFrameMillis = 0;
const unsigned long WIND_FRAME_INTERVAL = 50; // 50ms마다 한 칸 이동 (속도 증가)

// breathing 애니메이션 상태
unsigned long lastBreathUpdate = 0;
const unsigned long BREATH_INTERVAL_MS = 3;  // 속도 증가 (더 빠른 breathing)
int breathValue = 0;   // 현재 breathing 값
int breathDir   = 1;   // +1 / -1
int breathMax = 255;   // 현재 최대 밝기 (동적으로 변경됨)

// =========================
// 시리얼 디버깅
// =========================
unsigned long lastDebugTime = 0;
const unsigned long DEBUG_INTERVAL = 1000; // 1초마다 출력

// =========================
// 유틸: 전체 끄기
// =========================
void clearAll() {
  stripRed.clear();
  stripGreen.clear();
  stripBlue.clear();
  stripYellow.clear();
}

// =========================
// 풍력 경로 매핑
// =========================

// 현재 windAnim.scenario 에 따른 최대 프레임 수
int maxFramesForCurrentWind() {
  switch (windAnim.scenario) {
    case WIND_A3_ONLY: return LEN_A3_PATH;
    case WIND_A2_ONLY: return LEN_A2_PATH;
    case WIND_BOTH:
      // A3는 0~27, A2는 A2_START_FRAME에서 시작
      return max(LEN_A3_PATH, A2_START_FRAME + LEN_A2_PATH);
    case MANUAL_ONLY: return LEN_MANUAL_PATH;
    case WIND_A3_MANUAL:
      // A3(0~27)와 MANUAL(0~8) 중 긴 것
      return max(LEN_A3_PATH, LEN_MANUAL_PATH);
    case WIND_A2_MANUAL:
      // A2(7~27)와 MANUAL(0~8) 중 긴 것
      return max(A2_START_FRAME + LEN_A2_PATH, LEN_MANUAL_PATH);
    case WIND_BOTH_MANUAL:
      // A3(0~27), A2(7~27), MANUAL(0~8) 중 가장 긴 것
      return max(max(LEN_A3_PATH, A2_START_FRAME + LEN_A2_PATH), LEN_MANUAL_PATH);
  }
  return LEN_A3_PATH;
}

// =========================
// 경로 매핑 함수
// =========================

// A3 경로에서 step(0~LEN_A3_PATH-1)이 어느 스트립/픽셀인지
// - step 0~4 : D6 index 0~4
// - step 5~27: D8 index 0~22
bool getA3Position(int step, uint8_t &stripId, int &pixelIndex) {
  if (step < 0 || step >= LEN_A3_PATH) return false;

  if (step < NUM_GREEN_PIXELS) {
    // D6 구간
    stripId = 0;        // 0 = D6 (GREEN)
    pixelIndex = step;  // 0~4
  } else {
    // D8 구간
    stripId = 1;        // 1 = D8 (YELLOW)
    pixelIndex = step - NUM_GREEN_PIXELS; // 0~22
  }
  return true;
}

// A2 경로에서 step(0~LEN_A2_PATH-1)이 어느 스트립/픽셀인지
// - step 0~4 : D7 index 0~4
// - step 5~20: D8 index 7~22
bool getA2Position(int step, uint8_t &stripId, int &pixelIndex) {
  if (step < 0 || step >= LEN_A2_PATH) return false;

  if (step < NUM_BLUE_PIXELS) {
    // D7 구간
    stripId = 2;        // 2 = D7 (BLUE)
    pixelIndex = step;  // 0~4
  } else {
    // D8 구간 (7번 픽셀부터 시작)
    stripId = 1;        // 1 = D8 (YELLOW)
    pixelIndex = 7 + (step - NUM_BLUE_PIXELS); // 7~22
  }
  return true;
}

// 수동 발전 경로에서 step(0~LEN_MANUAL_PATH-1)이 어느 스트립/픽셀인지
// - step 0~2 : D5 index 0~2
// - step 3~8 : D8 index 17~22
bool getManualPosition(int step, uint8_t &stripId, int &pixelIndex) {
  if (step < 0 || step >= LEN_MANUAL_PATH) return false;

  if (step < NUM_RED_PIXELS) {
    // D5 구간
    stripId = 3;        // 3 = D5 (RED)
    pixelIndex = step;  // 0~2
  } else {
    // D8 구간 (17번 픽셀부터 시작)
    stripId = 1;        // 1 = D8 (YELLOW)
    pixelIndex = 17 + (step - NUM_RED_PIXELS); // 17~22
  }
  return true;
}

// =========================
// 풍력 패킷 시작 / 진행 / 렌더
// =========================
void startWindAnimation(WindScenario scenario) {
  windAnim.running  = true;
  windAnim.scenario = scenario;
  windAnim.frame    = 0;
  lastWindFrameMillis = millis();
}

void stepWindAnimation() {
  if (!windAnim.running) return;

  unsigned long now = millis();
  if (now - lastWindFrameMillis < WIND_FRAME_INTERVAL) return;
  lastWindFrameMillis = now;

  windAnim.frame++;
  if (windAnim.frame >= maxFramesForCurrentWind()) {
    // HOUSE까지 도착 완료
    windAnim.running = false;
  }
}

void renderWindAnimation() {
  if (!windAnim.running) {
    clearAll();
    stripRed.show();
    stripGreen.show();
    stripBlue.show();
    stripYellow.show();
    return;
  }

  // 배경은 모두 OFF, 노란 포인트만 표시
  stripRed.clear();
  stripGreen.clear();
  stripBlue.clear();
  stripYellow.clear();

  int stepA3 = -1;
  int stepA2 = -1;
  int stepManual = -1;

  // A3 경로 계산
  if (windAnim.scenario == WIND_A3_ONLY || windAnim.scenario == WIND_BOTH ||
      windAnim.scenario == WIND_A3_MANUAL || windAnim.scenario == WIND_BOTH_MANUAL) {
    if (windAnim.frame < LEN_A3_PATH) {
      stepA3 = windAnim.frame;
    }
  }
  
  // A2 경로 계산
  if (windAnim.scenario == WIND_A2_ONLY) {
    // A2_ONLY는 frame 0에서 시작
    if (windAnim.frame < LEN_A2_PATH) {
      stepA2 = windAnim.frame;
    }
  } else if (windAnim.scenario == WIND_BOTH || windAnim.scenario == WIND_A2_MANUAL || 
             windAnim.scenario == WIND_BOTH_MANUAL) {
    // A2_START_FRAME 오프셋 사용
    if (windAnim.frame >= A2_START_FRAME &&
        windAnim.frame < A2_START_FRAME + LEN_A2_PATH) {
      stepA2 = windAnim.frame - A2_START_FRAME;
    }
  }
  
  // MANUAL 경로 계산
  if (windAnim.scenario == MANUAL_ONLY || windAnim.scenario == WIND_A3_MANUAL ||
      windAnim.scenario == WIND_A2_MANUAL || windAnim.scenario == WIND_BOTH_MANUAL) {
    if (windAnim.frame < LEN_MANUAL_PATH) {
      stepManual = windAnim.frame;
    }
  }

  uint8_t stripIdA3 = 0, stripIdA2 = 0, stripIdManual = 0;
  int     pixA3     = -1, pixA2     = -1, pixManual = -1;
  bool hasA3 = (stepA3 >= 0) && getA3Position(stepA3, stripIdA3, pixA3);
  bool hasA2 = (stepA2 >= 0) && getA2Position(stepA2, stripIdA2, pixA2);
  bool hasManual = (stepManual >= 0) && getManualPosition(stepManual, stripIdManual, pixManual);

  uint8_t yr = 200, yg = 200, yb = 0; // 노란 포인트

  if (hasA3) {
    if (stripIdA3 == 0) {
      stripGreen.setPixelColor(pixA3, stripGreen.Color(yr, yg, yb));   // D6
    } else {
      stripYellow.setPixelColor(pixA3, stripYellow.Color(yr, yg, yb)); // D8
    }
  }
  if (hasA2) {
    if (stripIdA2 == 2) {
      stripBlue.setPixelColor(pixA2, stripBlue.Color(yr, yg, yb));     // D7
    } else {
      stripYellow.setPixelColor(pixA2, stripYellow.Color(yr, yg, yb)); // D8
    }
  }
  if (hasManual) {
    if (stripIdManual == 3) {
      stripRed.setPixelColor(pixManual, stripRed.Color(yr, yg, yb));   // D5
    } else {
      stripYellow.setPixelColor(pixManual, stripYellow.Color(yr, yg, yb)); // D8
    }
  }

  stripRed.show();
  stripGreen.show();
  stripBlue.show();
  stripYellow.show();
}

// 센서 스케일 값 저장 (디버깅용)
float solarScaled = 0;
float wind1Scaled = 0;
float wind2Scaled = 0;

// 센서 원시 아날로그 값 저장 (디버깅용)
int sensorRawA0 = 0;
int sensorRawA1 = 0;
int sensorRawA2 = 0;
int sensorRawA3 = 0;

// =========================
// 센서 읽어서 플래그 갱신 (house1.ino + house2.ino 스타일)
// =========================
void updateFlagsFromSensors() {
  // 아날로그 읽기
  sensorRawA0 = analogRead(PIN_SOLAR_1);  // A0
  sensorRawA1 = analogRead(PIN_SOLAR_2);  // A1
  sensorRawA2 = analogRead(PIN_WIND_1);   // A2
  sensorRawA3 = analogRead(PIN_WIND_2);   // A3
  
  int solarRaw1 = sensorRawA0;
  int solarRaw2 = sensorRawA1;
  int windRaw1  = sensorRawA2;
  int windRaw2  = sensorRawA3;

  // 평균값 계산 (house1.ino 스타일)
  float solarAvg = (solarRaw1 + solarRaw2) / 2.0f;
  float wind1Avg = windRaw1;
  float wind2Avg = windRaw2;

  // 이동 평균 필터 적용 (house2.ino 스타일)
  solarHistory[historyIndex % 5] = solarAvg;
  wind1History[historyIndex % 5] = wind1Avg;
  wind2History[historyIndex % 5] = wind2Avg;
  
  float solarFiltered = 0;
  float wind1Filtered = 0;
  float wind2Filtered = 0;
  for (int i = 0; i < 5; i++) {
    solarFiltered += solarHistory[i];
    wind1Filtered += wind1History[i];
    wind2Filtered += wind2History[i];
  }
  solarFiltered /= 5.0f;
  wind1Filtered /= 5.0f;
  wind2Filtered /= 5.0f;
  
  historyIndex++;

  // 0~1023 → 0~100 스케일 (house1.ino 스타일) - 필터링된 값 사용
  // 태양광: 550-900 범위를 0-100으로 매핑
  solarScaled = constrain(map(solarFiltered, 550, 900, 0, 100), 0, 100);
  // 풍력: 0-25 범위를 0-100으로 매핑
  wind1Scaled = constrain(map(wind1Filtered, 0, 25, 0, 100), 0, 100);
  wind2Scaled = constrain(map(wind2Filtered, 0, 25, 0, 100), 0, 100);

  // 테스트 모드가 아닐 때만 실제 센서 값으로 판단
  if (!testMode) {
    // 활성 상태 판단 (개별 임계값 사용)
    solarActive  = (solarScaled > THRESHOLD_MIN_SOLAR);
    windA2Active = (wind1Scaled > THRESHOLD_MIN_WIND);  // A2 = WIND_1
    windA3Active = (wind2Scaled > THRESHOLD_MIN_WIND);  // A3 = WIND_2
  }
  // 테스트 모드일 때는 시리얼 커맨드로 설정된 값 유지

  // 부하 상태는 loadMode로부터 결정
  loadActive = (loadMode != LOAD_OFF);
}

// =========================
// breathing (0~maxBrightness, 빠르게)
// =========================
void updateBreathing(uint8_t r, uint8_t g, uint8_t b, int maxBrightness = 255, unsigned long interval = BREATH_INTERVAL_MS) {
  unsigned long now = millis();
  if (now - lastBreathUpdate < interval) return;
  lastBreathUpdate = now;

  // 최대 밝기가 변경되면 breathValue 조정
  if (breathMax != maxBrightness) {
    if (breathValue > maxBrightness) {
      breathValue = maxBrightness;
    }
    breathMax = maxBrightness;
  }

  // 더 부드러운 breathing을 위해 작은 스텝으로 변경
  breathValue += breathDir;
  if (breathValue >= maxBrightness) {
    breathValue = maxBrightness;
    breathDir   = -1;
  } else if (breathValue <= 0) {
    breathValue = 0;
    breathDir   = 1;
  }

  uint8_t finalR = (r * breathValue) / maxBrightness;
  uint8_t finalG = (g * breathValue) / maxBrightness;
  uint8_t finalB = (b * breathValue) / maxBrightness;

  // 모든 픽셀에 동일한 색상 적용 (먼저 모두 설정)
  uint32_t color = stripGreen.Color(finalR, finalG, finalB);
  
  for (int i = 0; i < NUM_RED_PIXELS; i++) {
    stripRed.setPixelColor(i, color);
  }
  for (int i = 0; i < NUM_GREEN_PIXELS; i++) {
    stripGreen.setPixelColor(i, color);
  }
  for (int i = 0; i < NUM_BLUE_PIXELS; i++) {
    stripBlue.setPixelColor(i, color);
  }
  for (int i = 0; i < NUM_YELLOW_PIXELS; i++) {
    stripYellow.setPixelColor(i, color);
  }

  // 모든 스트립 업데이트
  stripRed.show();
  stripGreen.show();
  stripBlue.show();
  stripYellow.show();
}

// =========================
// loop에서 호출할 메인 업데이트
// =========================
void updateAnimation() {
  // 1) 센서/LED 상태 갱신
  updateFlagsFromSensors();

  bool windSourceActive = (windA2Active || windA3Active);

  // 1-1) 부하 ON → 빨간 브리딩 (최우선, wind 애니메이션 중단)
  if (loadActive) {
    // wind 애니메이션이 실행 중이면 즉시 중단
    if (windAnim.running) {
      windAnim.running = false;
      clearAll();
    }
    // LOAD_L1 (1층만): 약하게 breath (0~128)
    // LOAD_L2 (2층까지): 255까지 breath
    if (loadMode == LOAD_L1) {
      updateBreathing(255, 0, 0, 128);  // 최대 밝기 128
    } else { // LOAD_L2
      updateBreathing(255, 0, 0, 255);  // 최대 밝기 255
    }
    return;
  }

  // 2) 이미 진행 중인 풍력/수동 패킷이 있다면 → 끝까지 우선 실행
  if (windAnim.running) {
    stepWindAnimation();
    renderWindAnimation();

    // 방금 프레임에서 끝났다면 (running -> false로 바뀐 경우)
    if (!windAnim.running) {
      // 끝난 직후 상태를 다시 보고, 여전히 wind/manual이 활성화되어 있다면 다음 패킷 시작
      bool needRestart = (windSourceActive || manualGenActive);
      if (needRestart) {
        // 우선순위: WIND + MANUAL 조합 > WIND 단독 > MANUAL 단독
        if (windSourceActive && manualGenActive) {
          // WIND + MANUAL 조합
          if (windA2Active && windA3Active) {
            startWindAnimation(WIND_BOTH_MANUAL);
          } else if (windA3Active) {
            startWindAnimation(WIND_A3_MANUAL);
          } else { // windA2Active only
            startWindAnimation(WIND_A2_MANUAL);
          }
        } else if (windSourceActive) {
          // WIND 단독
          if (windA2Active && windA3Active) {
            startWindAnimation(WIND_BOTH);
          } else if (windA3Active) {
            startWindAnimation(WIND_A3_ONLY);
          } else { // windA2Active only
            startWindAnimation(WIND_A2_ONLY);
          }
        } else {
          // MANUAL 단독
          startWindAnimation(MANUAL_ONLY);
        }
        renderWindAnimation(); // 새 패킷 첫 프레임 바로 그림
      }
    }
    return; // 패킷이 돌고 있는 동안 다른 모드로 안 넘어감
  }

  // 3) 여기까지 왔으면, 현재는 패킷이 "안" 돌고 있는 상태

  // WIND 또는 MANUAL이 활성화되어 있으면 → 패킷 시작 (SOL보다 우선)
  if (windSourceActive || manualGenActive) {
    if (windSourceActive && manualGenActive) {
      // WIND + MANUAL 조합
      if (windA2Active && windA3Active) {
        startWindAnimation(WIND_BOTH_MANUAL);
      } else if (windA3Active) {
        startWindAnimation(WIND_A3_MANUAL);
      } else { // windA2Active only
        startWindAnimation(WIND_A2_MANUAL);
      }
    } else if (windSourceActive) {
      // WIND 단독
      if (windA2Active && windA3Active) {
        startWindAnimation(WIND_BOTH);
      } else if (windA3Active) {
        startWindAnimation(WIND_A3_ONLY);
      } else { // windA2Active only
        startWindAnimation(WIND_A2_ONLY);
      }
    } else {
      // MANUAL 단독
      startWindAnimation(MANUAL_ONLY);
    }
    renderWindAnimation();
    return;
  }

  // 태양만 → 초록 브리딩 (최하위 우선순위)
  if (solarActive) {
    updateBreathing(0, 255, 0);
    return;
  }

  // 아무 것도 없으면 OFF (idle)
  clearAll();
  stripRed.show();
  stripGreen.show();
  stripBlue.show();
  stripYellow.show();
}

// =========================
// 버튼 입력 & 모드 전환 (house1.ino 스타일)
// =========================
void updateButton() {
  int reading = digitalRead(PIN_BTN_MODE);

  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }

  if ((millis() - lastDebounceTime) > debounceDelay) {
    if (reading != buttonState) {
      buttonState = reading;
      // 버튼이 눌릴 때(LOW)만 모드 변경
      if (buttonState == LOW) {
        // 모드: OFF → L1 → L2 → OFF ...
        if (loadMode == LOAD_OFF) {
          loadMode = LOAD_L1;
        } else if (loadMode == LOAD_L1) {
          loadMode = LOAD_L2;
        } else {
          loadMode = LOAD_OFF;
        }
      }
    }
  }
  lastButtonState = reading;
}

// =========================
// 수동 발전 버튼 입력 (D3)
// =========================
void updateManualGenButton() {
  int reading = digitalRead(PIN_BTN_MANUAL_GEN);

  if (reading != lastManualGenButtonState) {
    lastManualGenDebounceTime = millis();
  }

  if ((millis() - lastManualGenDebounceTime) > debounceDelay) {
    if (reading != manualGenButtonState) {
      manualGenButtonState = reading;
      // 버튼이 눌릴 때(LOW)만 에너지 증가
      if (manualGenButtonState == LOW) {
        // 에너지 즉시 증가
        storedEnergy += MANUAL_GEN_ENERGY_PER_CLICK;
        if (storedEnergy > ENERGY_MAX) storedEnergy = ENERGY_MAX;

        manualGenActive = true;
        lastManualGenClickTime = millis();
        Serial.print(F("M:"));
        Serial.println((int)storedEnergy);
      }
    }
  }
  lastManualGenButtonState = reading;

  // 타임아웃 체크: 마지막 클릭 후 일정 시간 경과 시 비활성화
  if (manualGenActive && (millis() - lastManualGenClickTime > MANUAL_GEN_TIMEOUT)) {
    manualGenActive = false;
  }
}

// =========================
// 에너지 누적 계산
// =========================
void updateEnergy() {
  unsigned long now = millis();
  if (now - lastEnergyUpdate < ENERGY_UPDATE_INTERVAL_MS) return;
  
  float deltaTime = (now - lastEnergyUpdate) / 1000.0f;  // 초 단위
  lastEnergyUpdate = now;

  // 발전량 계산 (스케일된 값 기반)
  float generationRate = 0.0f;
  if (solarActive) {
    generationRate += solarScaled * GEN_RATE_SCALE;
  }
  if (windA2Active) {
    generationRate += wind1Scaled * GEN_RATE_SCALE;
  }
  if (windA3Active) {
    generationRate += wind2Scaled * GEN_RATE_SCALE;
  }
  if (manualGenActive) {
    generationRate += manualGenScaled * GEN_RATE_SCALE;
  }

  // 소모량 계산
  float consumptionRate = 0.0f;
  if (loadMode == LOAD_L1) {
    consumptionRate = CONSUME_RATE_L1;
  } else if (loadMode == LOAD_L2) {
    consumptionRate = CONSUME_RATE_L2;
  }

  // 에너지 갱신
  float netRate = generationRate - consumptionRate;
  storedEnergy += netRate * deltaTime;
  
  // 범위 제한
  if (storedEnergy < 0) storedEnergy = 0;
  if (storedEnergy > ENERGY_MAX) storedEnergy = ENERGY_MAX;
}

// =========================
// LCD 출력
// =========================
void updateLCD() {
  unsigned long now = millis();
  if (now - lastLcdUpdate < LCD_UPDATE_INTERVAL) return;
  lastLcdUpdate = now;

  lcd.clear();
  lcd.setCursor(0, 0);
  
  // 첫 번째 줄: 에너지
  lcd.print("E:");
  lcd.print((int)storedEnergy);
  lcd.print("/");
  lcd.print((int)ENERGY_MAX);
  lcd.print(" ");
  
  // 상태 표시 (모든 조합 가능)
  if (loadActive) {
    lcd.print(loadMode == LOAD_L1 ? "L1" : "L2");
  } else {
    // 발전 상태 조합 표시
    bool hasGen = false;
    if (solarActive) {
      lcd.print("S");
      hasGen = true;
    }
    if (windA2Active || windA3Active) {
      if (hasGen) lcd.print("+");
      lcd.print("W");
      hasGen = true;
    }
    if (manualGenActive) {
      if (hasGen) lcd.print("+");
      lcd.print("M");
      hasGen = true;
    }
    if (!hasGen) {
      lcd.print("IDLE");
    }
  }
  
  // 두 번째 줄: 발전량/소모량
  lcd.setCursor(0, 1);
  
  // 발전량 계산
  float genRate = 0.0f;
  if (solarActive) genRate += solarScaled * GEN_RATE_SCALE;
  if (windA2Active) genRate += wind1Scaled * GEN_RATE_SCALE;
  if (windA3Active) genRate += wind2Scaled * GEN_RATE_SCALE;
  if (manualGenActive) genRate += manualGenScaled * GEN_RATE_SCALE;
  
  // 소모량 계산
  float consRate = 0.0f;
  if (loadMode == LOAD_L1) consRate = CONSUME_RATE_L1;
  else if (loadMode == LOAD_L2) consRate = CONSUME_RATE_L2;
  
  // 발전량 표시
  if (genRate > 0.01f) {
    lcd.print("+");
    lcd.print(genRate, 1);
    lcd.print(" ");
  }
  
  // 소모량 표시
  if (consRate > 0.01f) {
    lcd.print("-");
    lcd.print(consRate, 1);
    lcd.print(" ");
  }
  
  // 순 증감 표시
  if (genRate > 0.01f || consRate > 0.01f) {
    float net = genRate - consRate;
    if (net > 0.01f) {
      lcd.print("=+");
      lcd.print(net, 1);
    } else if (net < -0.01f) {
      lcd.print("=");
      lcd.print(net, 1);
    } else {
      lcd.print("=0");
    }
  } else {
    lcd.print("STANDBY");
  }
}

// =========================
// 부하 LED 제어 (house1.ino 스타일)
// =========================
void updateLoadLEDs() {
  if (loadMode == LOAD_OFF) {
    digitalWrite(PIN_LED_1, LOW);
    digitalWrite(PIN_LED_2, LOW);
    digitalWrite(PIN_LED_3, LOW);
    digitalWrite(PIN_LED_4, LOW);
    digitalWrite(PIN_LED_5, LOW);
  } else if (loadMode == LOAD_L1) {
    digitalWrite(PIN_LED_1, HIGH);
    digitalWrite(PIN_LED_2, HIGH);
    digitalWrite(PIN_LED_3, HIGH);
    digitalWrite(PIN_LED_4, LOW);
    digitalWrite(PIN_LED_5, LOW);
  } else { // LOAD_L2
    digitalWrite(PIN_LED_1, HIGH);
    digitalWrite(PIN_LED_2, HIGH);
    digitalWrite(PIN_LED_3, HIGH);
    digitalWrite(PIN_LED_4, HIGH);
    digitalWrite(PIN_LED_5, HIGH);
  }
}

// =========================
// 시리얼 커맨드 처리
// =========================
void processSerialCommands() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    
    // 남은 개행 문자 제거 (최대 3개까지만)
    for (int i = 0; i < 3 && Serial.available() > 0; i++) {
      if (Serial.peek() == '\n' || Serial.peek() == '\r') {
        Serial.read();
      } else {
        break;
      }
    }
    
    testMode = true;  // 커맨드 입력 시 테스트 모드 활성화
    
    switch (cmd) {
      case 'a':
        windA2Active = true;
        windA3Active = false;
        solarActive = false;
        windAnim.running = false;
        Serial.println(F("W1"));
        break;
        
      case 'b':
        windA2Active = false;
        windA3Active = true;
        solarActive = false;
        windAnim.running = false;
        Serial.println(F("W2"));
        break;
        
      case 'c':
        windA2Active = true;
        windA3Active = true;
        solarActive = false;
        windAnim.running = false;
        Serial.println(F("W1+W2"));
        break;
        
      case 'd':
        windA2Active = false;
        windA3Active = false;
        solarActive = true;
        windAnim.running = false;
        Serial.println(F("SOL"));
        break;
        
      case 'e':
        solarActive = true;
        windA2Active = true;
        windA3Active = false;
        Serial.println(F("S+W"));
        break;
        
      case 'f':
        loadMode = LOAD_L1;
        loadActive = true;
        updateLoadLEDs();
        Serial.println(F("L1"));
        break;
        
      case 'g':
        loadMode = LOAD_L2;
        loadActive = true;
        updateLoadLEDs();
        Serial.println(F("L2"));
        break;
        
      case 'h':
        windA2Active = false;
        windA3Active = false;
        solarActive = false;
        loadMode = LOAD_OFF;
        loadActive = false;
        windAnim.running = false;
        Serial.println(F("OFF"));
        break;
        
      case 'r':
        testMode = false;
        windAnim.running = false;
        Serial.println(F("RST"));
        break;
        
      default:
        Serial.println(F("?"));
        break;
    }
    Serial.flush(); // 시리얼 전송 완료 대기
    delay(10); // 안정화
  }
}

// =========================
// 아날로그 값만 출력
// =========================
void printAnalogValues() {
  unsigned long now = millis();
  if (now - lastDebugTime < DEBUG_INTERVAL) return;
  lastDebugTime = now;

  Serial.print(F("A0="));
  Serial.print(sensorRawA0);
  Serial.print(F(" A1="));
  Serial.print(sensorRawA1);
  Serial.print(F(" A2="));
  Serial.print(sensorRawA2);
  Serial.print(F(" A3="));
  Serial.print(sensorRawA3);
  Serial.print(F(" | S="));
  Serial.print(solarScaled, 1);
  Serial.print(F(" W1="));
  Serial.print(wind1Scaled, 1);
  Serial.print(F(" W2="));
  Serial.print(wind2Scaled, 1);
  Serial.println();
}



// =========================
// setup / loop
// =========================
void setup() {
  Serial.begin(115200);
  delay(100); // 시리얼 안정화

  Serial.println(F("================================="));
  Serial.println(F("  Renewable Energy House v1.0"));
  Serial.println(F("  NeoPixel Animation System"));
  Serial.println(F("================================="));
  Serial.println();

  // LCD 초기화
  lcd.begin();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Energy House");
  lcd.setCursor(0, 1);
  lcd.print("Initializing...");
  delay(1000);
  lcd.clear();

  // 버튼
  pinMode(PIN_BTN_MODE, INPUT_PULLUP);
  pinMode(PIN_BTN_MANUAL_GEN, INPUT_PULLUP);  // D3 수동 발전 버튼

  // 아날로그 센서 핀 (INPUT 모드)
  pinMode(PIN_SOLAR_1, INPUT);  // A0
  pinMode(PIN_SOLAR_2, INPUT);  // A1
  pinMode(PIN_WIND_1, INPUT);   // A2
  pinMode(PIN_WIND_2, INPUT);   // A3

  // 부하 LED
  pinMode(PIN_LED_1, OUTPUT);
  pinMode(PIN_LED_2, OUTPUT);
  pinMode(PIN_LED_3, OUTPUT);
  pinMode(PIN_LED_4, OUTPUT);
  pinMode(PIN_LED_5, OUTPUT);

  // 네오픽셀 초기화
  stripRed.begin();
  stripGreen.begin();
  stripBlue.begin();
  stripYellow.begin();

  stripRed.clear();
  stripGreen.clear();
  stripBlue.clear();
  stripYellow.clear();

  stripRed.show();
  stripGreen.show();
  stripBlue.show();
  stripYellow.show();

  // 부하 LED 초기화
  updateLoadLEDs();

  Serial.println(F("Ready"));
}

void loop() {
  // 0) 시리얼 커맨드 처리 (최우선)
  processSerialCommands();

  // 1) 버튼 입력 & 모드 전환
  updateButton();

  // 1-1) 수동 발전 버튼 입력
  updateManualGenButton();

  // 2) 부하 LED 업데이트
  updateLoadLEDs();

  // 3) 에너지 누적 계산
  updateEnergy();

  // 4) 네오픽셀 애니메이션
  updateAnimation();

  // 5) LCD 업데이트
  updateLCD();

  // 6) 시리얼 디버깅 출력 (아날로그 값만)
  printAnalogValues();
}
