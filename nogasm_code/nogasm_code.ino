// Protogasm Code, forked from Nogasm Code Rev. 3
/* Drives a vibrator and uses changes in pressure of an inflatable buttplug
 * to estimate a user's closeness to orgasm, and turn off the vibrator
 * before that point.
 * A state machine updating at 60Hz creates different modes and option menus
 * that can be identified by the color of the LEDs, especially the RGB LED
 * in the central button/encoder knob.
 *   
 * [Red]    Manual Vibrator Control
 * [Blue]   Automatic vibrator edging, knob adjusts orgasm detection sensitivity
 *     --- Long Press Settings Menu's --- 
 *  // UPDATED Menu flow: User Mode → Ramp Speed → Cooldown → Motor Speed → Pattern → Pressure → Brightness → (back to User Mode)
 * [yellow Breathing]  User Mode select - select between variations of cooldown timers and automatic motor or presure control.
 * [Rotating blue ring] Set the motor ramp up time for modes. Start at 10 seconds and progresses by 5 seconds for each led, up to 120 seconds.
 * [Rotating Purple ring] Set the Edge cool down time for modes 1,3,&4 only. Start at 10 seconds and progresses by 5 for each led, up to 120 seconds.
 * [Green]  Setting menu for maximum vibrator speed in automatic mode
 * [Motor pattern select menu] select varable motor patterns. works with motor ramp up in automatic edge mode. 
 * [Cyan]  Debubbing menu to show data from the pressure sensor ADC.
 * [White with yellow trail] Brightness menu. Adjust led brightness. 
 * 
 *    --- New User Mode select menu functions [Yellow breathing] ---
 *  Mode 1: standard mode: motor ramps up and shuts off based on ramp up & cool down menu's. Sensitivity is updated manualy by user.
 *  Mode 2: Regressive Timer mode: Same functions as mode 1 but has a timer that regresses after each edge. starts at 120 seconds, regresses by 3 seconds after each edge. min time is 10 sec cool down. should take about 45 min.
 *  Mode 3: Progressive sensitivity mode: Same functions as mode 1 but increases sensitivity by one led after each edge. 
 *  Mode 4: Presure responsive mode: as plug presure increases motor speed ramps down quickly. 
 *  Mode 5: Progressive timer mode: Inverted function as mode 2 with mode 4 function added in. starts at 2 seconds and progresses by 2 seconds after each edge. max cool down is 120 seconds. should take an hour to hit 120 secons 
 *  Mode 6: Combines Modes 5 & 3: Progressive timer, presure response, and progressive sensitivity.
 *  Mode 7: Combines Modes 2,3,&4: Regressive timer, presure response, and progressive sensitivity. 
 * 
 * Settings like edging sensitivity, or maximum motor speed are stored in EEPROM,
 * so they are saved through power-cycling.
 * 
 * In the automatic edging mode, the vibrator speed will linearly ramp up to full
 * speed (set in the green menu) over 30 seconds. If a near-orgasm is detected,
 * the vibrator abruptly turns off for 15 seconds, then begins ramping up again.
 * 
 * The motor will beep during power on/off, and if the plug pressure rises above
 * the maximum the board can read - this condition could lead to a missed orgasm 
 * if unchecked. The analog gain for the sensor is adjustable via a trimpot to
 * accomidate different types of plugs that have higher/lower resting pressures.
 * 
 * Motor speed, current pressure, and average pressure are reported via USB serial
 * at 115200 baud. Timestamps can also be enabled, from the main loop.
 * 
 * There is some framework for more features like an adjustable "cool off" time 
 * other than the default 15 seconds, and options for LED brightness and enabling/
 * disabling beeps.
 * 
 * Note - Do not set all the LEDs to white at full brightness at once
 * (RGB 255,255,255) It may overheat the voltage regulator and cause the board 
 * to reset.

 * EEPROM Save/Restore (sequential):
 *   0 = userMode
 *   1 = cooldown
 *   2 = minimumcooldown
 *   3 = sensitivity
 *   4 = maxMotorSpeed
 *   5 = motorPattern
 *   6 = rampUp
 *   7 = ledBrightness
 */

//=======Libraries===============================
#include <Encoder.h>
#include <EEPROM.h>
#include "FastLED.h"
#include "RunningAverage.h"

//=======Hardware Setup===============================
//LEDs
#define NUM_LEDS 24
#define LED_PIN 12
#define LED_TYPE    WS2812B
#define COLOR_ORDER GRB
#define BRIGHTNESS 50

//Encoder
#define ENC_SW   5
Encoder myEnc(3, 2);
#define ENC_SW_UP   HIGH
#define ENC_SW_DOWN LOW

//Motor
#define MOTPIN 9
#define MOTOR_MIN_RUNNING 29

//Pressure Sensor
#define BUTTPIN A0
#define OVERSAMPLE 4
#define ADC_MAX 1023

//=======EEPROM Addresses============================
#define EEPROM_USERMODE_ADDR       0
#define EEPROM_COOLDOWN_ADDR       1
#define EEPROM_MINCOOLDOWN_ADDR    2
#define EEPROM_SENSITIVITY_ADDR    3
#define EEPROM_MAX_SPEED_ADDR      4
#define EEPROM_PATTERN_ADDR        5
#define EEPROM_RAMP_SPEED_ADDR     6
#define EEPROM_BRIGHTNESS_ADDR     7

//=======Software/Timing options=====================
#define FREQUENCY 60
#define LONG_PRESS_MS 600
#define V_LONG_PRESS_MS 2500

#define period (1000/FREQUENCY)

//Running pressure average
#define RA_HIST_SECONDS 2
#define RA_FREQUENCY 6
#define RA_TICK_PERIOD (FREQUENCY / RA_FREQUENCY)
RunningAverage raPressure(RA_FREQUENCY*RA_HIST_SECONDS);

//=======State Machine Modes=========================
#define MANUAL      1
#define AUTO        2
#define OPT_SPEED   3
#define OPT_RAMPSPD 4
#define OPT_BEEP    5
#define OPT_PRES    6
#define OPT_USER_MODE 7
#define OPT_PATTERN 8
#define OPT_COOLDOWN 9

//Button states
#define BTN_NONE   0
#define BTN_SHORT  1
#define BTN_LONG   2
#define BTN_V_LONG 3

//=======Global Settings=============================
#define MOT_MAX 255
#define MOT_MIN 45
#define MAX_PRESSURE_LIMIT 600

// Pattern definitions
#define PATTERN_NONE 0
#define PATTERN_PULSE 1
#define PATTERN_WAVE 2
#define PATTERN_RAMP 3
#define PATTERN_HEARTBEAT 4
#define PATTERN_STACCATO 5
#define PATTERN_ERUPTION 6
#define PATTERN_RANDOM 7
#define PATTERN_COUNT 8 

static unsigned long patternRandomSeed = 0;
static float lastRandomValue = 0.0;
static unsigned long lastRandomUpdate = 0;

CRGB leds[NUM_LEDS];

// Core variables
uint8_t state = MANUAL;
uint8_t sensitivity = 0;
uint8_t userMode = 1;
const uint8_t userModeTotal = 7;
uint8_t motorPattern = PATTERN_NONE;
int pressure = 0;
int averagePressure = 0;
int rampUp = 30;
int pressureLimit = 600;
uint8_t maxMotorSpeed = 255;
float motorSpeed = 0;
float baseMotorSpeed = 0;
uint8_t cooldown = 120;
uint8_t maxCooldown = 180;
uint8_t minimumcooldown = 1;
uint8_t ledBrightness = BRIGHTNESS;

bool inCooldown = false;
unsigned long cooldownStart = 0;

// Mode-specific timers
uint8_t mode5CooldownTime = 2;
uint8_t mode6CooldownTime = 2;
uint8_t mode7CooldownTime = 120;
uint8_t mode2CooldownTime = 120;

// Auto mode state structure
struct AutoModeState {
    float motorIncrement;
    uint8_t lastUserMode;
    
    struct {
        bool initialized : 1;
        int8_t lastKnobPos;
        uint8_t progressionCount;
        uint8_t maxProgressions;
    } mode3, mode6, mode7;
} autoState = {0};

//=======Setup=======================================
void beep_motor(int f1, int f2, int f3) {
    analogWrite(MOTPIN, 0);
    delay(50);
    
    int E_freq_delay = 750;
    int F_freq_delay = 700;
    int A_freq_delay = 550;
    
    // Play E note (first)
    for(int i = 0; i < 420; i++) {
        analogWrite(MOTPIN, 104);
        delayMicroseconds(E_freq_delay/4);
        analogWrite(MOTPIN, 0);
        delayMicroseconds((E_freq_delay * 3)/4);
    }
    delay(100);
    
    // Play E note (second)
    for(int i = 0; i < 420; i++) {
        analogWrite(MOTPIN, 104);
        delayMicroseconds(E_freq_delay/4);
        analogWrite(MOTPIN, 0);
        delayMicroseconds((E_freq_delay * 3)/4);
    }
    delay(200);
    
    // Play E note (third)
    for(int i = 0; i < 420; i++) {
        analogWrite(MOTPIN, 104);
        delayMicroseconds(E_freq_delay/4);
        analogWrite(MOTPIN, 0);
        delayMicroseconds((E_freq_delay * 3)/4);
    }
    delay(100);
    
    // Play F note
    for(int i = 0; i < 420; i++) {
        analogWrite(MOTPIN, 104);
        delayMicroseconds(F_freq_delay/4);
        analogWrite(MOTPIN, 0);
        delayMicroseconds((F_freq_delay * 3)/4);
    }
    delay(100);
    
    // Play A note (finale)
    for(int i = 0; i < 540; i++) {
        analogWrite(MOTPIN, 104);
        delayMicroseconds(A_freq_delay/4);
        analogWrite(MOTPIN, 0);
        delayMicroseconds((A_freq_delay * 3)/4);
    }
    
    analogWrite(MOTPIN, 0);
    delay(50);
}

void setup() {
    pinMode(ENC_SW, INPUT);
    digitalWrite(ENC_SW, HIGH);
    analogReference(EXTERNAL);

    // PWM frequency adjustment
    #define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit));
    #define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit));
    sbi(TCCR1B, CS10);
    cbi(TCCR1B, CS11);
    cbi(TCCR1B, CS12);

    pinMode(MOTPIN, OUTPUT);
    pinMode(BUTTPIN, INPUT);

    raPressure.clear();
    digitalWrite(MOTPIN, LOW);
    delay(3000);

    FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, NUM_LEDS).setCorrection(TypicalLEDStrip);
    FastLED.setBrightness(BRIGHTNESS);

    loadSettings();
    beep_motor(1047, 1396, 2093);
}

void loadSettings() {
    uint8_t temp;
    
    temp = EEPROM.read(EEPROM_SENSITIVITY_ADDR);
    if (temp <= 255) sensitivity = temp;
    
    temp = EEPROM.read(EEPROM_MAX_SPEED_ADDR);
    if (temp <= MOT_MAX) maxMotorSpeed = temp;
    
    temp = EEPROM.read(EEPROM_USERMODE_ADDR);
    // Handle old mode numbers for backward compatibility
    if (temp == 2 || temp == 3) temp = 1;
    else if (temp == 4) temp = 2;
    else if (temp == 5) temp = 3;
    else if (temp == 6) temp = 4;
    else if (temp == 7) temp = 5;
    else if (temp == 8) temp = 6;
    
    if (temp >= 1 && temp <= userModeTotal) userMode = temp;
    
    temp = EEPROM.read(EEPROM_COOLDOWN_ADDR);
    if (temp >= 1 && temp <= maxCooldown) cooldown = temp;
    
    temp = EEPROM.read(EEPROM_MINCOOLDOWN_ADDR);
    if (temp >= 1 && temp <= maxCooldown) minimumcooldown = temp;
    
    temp = EEPROM.read(EEPROM_PATTERN_ADDR);
    if (temp < PATTERN_COUNT) motorPattern = temp;
    
    temp = EEPROM.read(EEPROM_RAMP_SPEED_ADDR);
    if (temp >= 10 && temp <= 60 && (temp - 10) % 5 == 0) {
        rampUp = temp;
    } else {
        rampUp = 30;
    }
    
    temp = EEPROM.read(EEPROM_BRIGHTNESS_ADDR);
    if (temp >= 10 && temp <= 255) {
        ledBrightness = temp;
        FastLED.setBrightness(ledBrightness);
    }
}

//=======LED Drawing Functions=================
void draw_cursor_3(int pos, CRGB C1, CRGB C2, CRGB C3) {
    pos = constrain(pos, 0, NUM_LEDS * 3 - 1);
    uint8_t colorNum = pos / NUM_LEDS;
    uint8_t cursorPos = pos % NUM_LEDS;
    
    CRGB color = (colorNum == 0) ? C1 : (colorNum == 1) ? C2 : C3;
    leds[cursorPos] = color;
}

void draw_cursor(int pos, CRGB C1) {
    pos = constrain(pos, 0, NUM_LEDS - 1);
    leds[pos] = C1;
}

void draw_bars_3(int pos, CRGB C1, CRGB C2, CRGB C3) {
    pos = constrain(pos, 0, NUM_LEDS * 3 - 1);
    uint8_t colorNum = pos / NUM_LEDS;
    uint8_t barPos = pos % NUM_LEDS;
    
    switch (colorNum) {
        case 0:
            fill_gradient_RGB(leds, 0, C1, barPos, C1);
            break;
        case 1:
            fill_gradient_RGB(leds, 0, C1, barPos, C2);
            break;
        case 2:
            fill_gradient_RGB(leds, 0, C2, barPos, C3);
            break;
    }
}

float applyMotorPattern(float baseSpeed) {
    if (motorPattern == PATTERN_NONE || baseSpeed < MOT_MIN) {
        return baseSpeed;
    }
    
    unsigned long currentTime = millis();
    float intensity = (userMode >= 4 && userMode <= 7) ? 0.15 : 0.3;
    float modulation = 0.0;
    
    switch (motorPattern) {
        case PATTERN_PULSE: {
            float pulsePhase = (currentTime % 1000) / 1000.0;
            if (pulsePhase < 0.3) {
                modulation = intensity;
            } else {
                modulation = -0.8 * intensity;
            }
            break;
        }
            
        case PATTERN_WAVE: {
            float wavePhase = (currentTime % 3000) / 3000.0;
            modulation = sin(wavePhase * 2.0 * PI) * intensity;
            break;
        }
            
        case PATTERN_RAMP: {
            float rampPhase = (currentTime % 4000) / 4000.0;
            if (rampPhase < 0.8) {
                modulation = (rampPhase / 0.8) * intensity;
            } else {
                modulation = -0.7 * intensity;
            }
            break;
        }

        case PATTERN_HEARTBEAT: {
            float heartPhase = (currentTime % 1200) / 1200.0;
            if (heartPhase < 0.1) {
                modulation = intensity;
            } else if (heartPhase < 0.2) {
                modulation = -0.6 * intensity;
            } else if (heartPhase < 0.3) {
                modulation = intensity * 0.8;
            } else {
                modulation = -0.8 * intensity;
            }
            break;
        }

        case PATTERN_STACCATO: {
            float staccatoPhase = (currentTime % 2000) / 2000.0;
            if (staccatoPhase < 0.6) {
                float pulsePhase = fmod(staccatoPhase * 8.0, 1.0);
                if (pulsePhase < 0.3) {
                    modulation = intensity;
                } else {
                    modulation = -0.9 * intensity;
                }
            } else {
                modulation = -0.8 * intensity;
            }
            break;
        }

        case PATTERN_ERUPTION: {
            float eruptPhase = (currentTime % 8000) / 8000.0;
            if (eruptPhase < 0.7) {
                float buildIntensity = (eruptPhase / 0.7);
                float fluctuation = sin(eruptPhase * 12.0 * PI) * 0.1;
                modulation = (buildIntensity * buildIntensity + fluctuation) * intensity;
            } else if (eruptPhase < 0.9) {
                float eruptionPhase = ((eruptPhase - 0.7) / 0.2) * 20.0;
                modulation = (sin(eruptionPhase * PI) * 0.5 + 0.5) * intensity;
            } else {
                float coolPhase = (eruptPhase - 0.9) / 0.1;
                modulation = (1.0 - coolPhase) * intensity * 0.3;
            }
            break;
        }

        case PATTERN_RANDOM: {
            if (currentTime - lastRandomUpdate > (300 + (patternRandomSeed % 500))) {
                if (patternRandomSeed == 0) {
                    patternRandomSeed = currentTime % 65536;
                }
                
                patternRandomSeed = (patternRandomSeed * 1103515245 + 12345) % 4294967296;
                lastRandomValue = ((float)(patternRandomSeed % 1000) / 1000.0) * 1.8 - 0.8;
                lastRandomUpdate = currentTime;
                
                patternRandomSeed = (patternRandomSeed * 1103515245 + 12345) % 4294967296;
            }
            
            modulation = lastRandomValue * intensity;
            break;
        }
    }
    
    float modulatedSpeed = baseSpeed * (1.0 + modulation);
    
    if (modulatedSpeed > 0 && modulatedSpeed < MOT_MIN) {
        modulatedSpeed = MOT_MIN;
    }
    
    return constrain(modulatedSpeed, 0, MOT_MAX);
}

void run_opt_pattern() {
    int knob = encLimitRead(0, PATTERN_COUNT - 1);
    motorPattern = knob;
    
    float previewBaseSpeed = MOT_MAX * 0.4;
    
    if (knob == PATTERN_NONE) {
        setMotorSpeed(0);
    } else {
        float previewSpeed = applyMotorPattern(previewBaseSpeed);
        setMotorSpeed((int)previewSpeed);
    }
    
    fill_solid(leds, NUM_LEDS, CRGB::Black);
    
    CRGB patternColors[] = {
        CRGB::White, CRGB::Red, CRGB::Blue, CRGB::Green, 
        CRGB::Magenta, CRGB::Orange, CRGB::Yellow, CRGB::Cyan
    };
    
    if (knob < PATTERN_COUNT) {
        if (knob == PATTERN_NONE) {
            for (int i = 0; i < NUM_LEDS; i += 8) {
                leds[i] = CRGB::White;
            }
        } else {
            unsigned long currentTime = millis();
            
            switch (knob) {
                case PATTERN_PULSE: {
                    float phase = (currentTime % 1000) / 1000.0;
                    if (phase < 0.3) {
                        for (int i = 0; i < NUM_LEDS; i += 3) {
                            leds[i] = CRGB::Red;
                        }
                    }
                    break;
                }
                case PATTERN_WAVE: {
                    float phase = (currentTime % 3000) / 3000.0;
                    uint8_t brightness = (sin(phase * 2.0 * PI) * 0.5 + 0.5) * 255;
                    for (int i = 0; i < NUM_LEDS; i += 4) {
                        leds[i] = CRGB::Blue;
                        leds[i].fadeToBlackBy(255 - brightness);
                    }
                    break;
                }
                case PATTERN_RAMP: {
                    float phase = (currentTime % 4000) / 4000.0;
                    uint8_t brightness = (phase < 0.8) ? (phase / 0.8) * 255 : 50;
                    for (int i = 0; i < NUM_LEDS; i += 3) {
                        leds[i] = CRGB::Green;
                        leds[i].fadeToBlackBy(255 - brightness);
                    }
                    break;
                }
                case PATTERN_HEARTBEAT: {
                    float phase = (currentTime % 1200) / 1200.0;
                    if (phase < 0.1 || (phase > 0.2 && phase < 0.3)) {
                        for (int i = 0; i < NUM_LEDS; i += 2) {
                            leds[i] = CRGB::Magenta;
                        }
                    }
                    break;
                }
                case PATTERN_STACCATO: {
                    float phase = (currentTime % 2000) / 2000.0;
                    if (phase < 0.6) {
                        float pulsePhase = fmod(phase * 8.0, 1.0);
                        if (pulsePhase < 0.3) {
                            for (int i = 0; i < NUM_LEDS; i += 6) {
                                leds[i] = CRGB::Orange;
                            }
                        }
                    }
                    break;
                }
                case PATTERN_ERUPTION: {
                    float phase = (currentTime % 8000) / 8000.0;
                    uint8_t brightness;
                    if (phase < 0.7) {
                        float buildIntensity = (phase / 0.7);
                        brightness = (buildIntensity * buildIntensity) * 255;
                    } else if (phase < 0.9) {
                        brightness = 255;
                    } else {
                        float coolPhase = (phase - 0.9) / 0.1;
                        brightness = (1.0 - coolPhase) * 255;
                    }
                    for (int i = 0; i < NUM_LEDS; i += 2) {
                        leds[i] = CRGB::Yellow;
                        leds[i].fadeToBlackBy(255 - brightness);
                    }
                    break;
                }
                case PATTERN_RANDOM: {
                    for (int i = 0; i < NUM_LEDS; i += 5) {
                        uint8_t brightness = ((currentTime + i * 100) % 800 < 400) ? 255 : 50;
                        leds[i] = CRGB::Cyan;
                        leds[i].fadeToBlackBy(255 - brightness);
                    }
                    break;
                }
                default: {
                    float phase = (currentTime % 1000) / 1000.0;
                    uint8_t brightness = (sin(phase * 2.0 * PI) * 0.5 + 0.5) * 255;
                    for (int i = 0; i < NUM_LEDS; i += 4) {
                        leds[i] = patternColors[knob];
                        leds[i].fadeToBlackBy(255 - brightness);
                    }
                    break;
                }
            }
        }
    }
}

void setMotorSpeed(int targetSpeed) {
    static int currentOutputSpeed = 0;
    
    if (targetSpeed > 0) {
        int speedDiff = abs(currentOutputSpeed - targetSpeed);
        if (speedDiff > 20) {
            currentOutputSpeed += (currentOutputSpeed < targetSpeed) ? 15 : -15;
            currentOutputSpeed = constrain(currentOutputSpeed, 0, targetSpeed);
        } else {
            currentOutputSpeed = targetSpeed;
        }
        
        analogWrite(MOTPIN, currentOutputSpeed);
    } else {
        currentOutputSpeed = 0;
        analogWrite(MOTPIN, 0);
    }
}

int encLimitRead(int minVal, int maxVal) {
    long encVal = myEnc.read();
    if (encVal > maxVal * 4) myEnc.write(maxVal * 4);
    else if (encVal < minVal * 4) myEnc.write(minVal * 4);
    return constrain(encVal / 4, minVal, maxVal);
}

void run_opt_cooldown() {
    motorSpeed = 0;
    analogWrite(MOTPIN, 0);
    
    int knobPos = encLimitRead(0, 22);
    int newCooldown = 10 + (knobPos * 5);
    cooldown = newCooldown;
    
    static unsigned long lastUpdate = 0;
    static int ringPos = 0;
    
    if (millis() - lastUpdate > (newCooldown * 10)) {
        ringPos = (ringPos + 1) % NUM_LEDS;
        lastUpdate = millis();
    }
    
    for (int i = 0; i < NUM_LEDS; i++) {
        int distance = min(abs(i - ringPos), NUM_LEDS - abs(i - ringPos));
        uint8_t brightness = map(distance, 0, NUM_LEDS/2, 255, 0);
        leds[i] = CHSV(192, 255, brightness);
    }
    
    if (knobPos < NUM_LEDS) {
        leds[knobPos] = CRGB::White;
    }
}

//=======Program Modes/States==================
void run_manual() {
    int knob = encLimitRead(0, NUM_LEDS - 1);
    
    if (knob == 0) {
        baseMotorSpeed = 0;
    } else {
        baseMotorSpeed = map(knob, 1, NUM_LEDS - 1, (float)MOTOR_MIN_RUNNING, (float)MOT_MAX);
    }
    
    motorSpeed = applyMotorPattern(baseMotorSpeed);
    setMotorSpeed((int)motorSpeed);

    int presDraw = map(constrain(pressure - averagePressure, 0, pressureLimit), 0, pressureLimit, 0, NUM_LEDS * 3);
    draw_bars_3(presDraw, CRGB::Green, CRGB::Yellow, CRGB::Red);
    draw_cursor(knob, CRGB::Red);
}

void handleAutoModeSensitivity(int knob);
void handleEdgeDetection();
void handleCooldownTiming();
void handleMotorControl(int deltaPressure);
void drawAutoModeCursor(int knob);
void handleMode3Logic(int knob);
void handleMode6Logic(int knob);
void handleMode7Logic(int knob);
void progressMode3Sensitivity();
void progressMode6Sensitivity();
void progressMode7Sensitivity();

void run_auto() {
    if (autoState.lastUserMode != userMode) {
        if (userMode == 6) autoState.mode6.initialized = false;
        if (userMode == 7) autoState.mode7.initialized = false;
        autoState.lastUserMode = userMode;
    }

    autoState.motorIncrement = ((float)maxMotorSpeed / ((float)FREQUENCY * (float)rampUp));
    int knob = encLimitRead(0, (3 * NUM_LEDS) - 1);

    handleAutoModeSensitivity(knob);

    int deltaPressure = pressure - averagePressure;

    if (deltaPressure > pressureLimit) {
        handleEdgeDetection();
    }

    if (inCooldown) {
        handleCooldownTiming();
    }
    
    if (!inCooldown && deltaPressure <= pressureLimit) {
        handleMotorControl(deltaPressure);
    }

    baseMotorSpeed = constrain(motorSpeed, 0, maxMotorSpeed);
    float finalSpeed = applyMotorPattern(baseMotorSpeed);
    
    if (inCooldown) {
        setMotorSpeed(0);
    } else {
        if (finalSpeed > 0 && finalSpeed < MOTOR_MIN_RUNNING && MOTOR_MIN_RUNNING > 0) {
            setMotorSpeed(MOTOR_MIN_RUNNING);
        } else {
            setMotorSpeed((int)finalSpeed);
        }
    }

    int presDraw = map(constrain(deltaPressure, 0, pressureLimit), 0, pressureLimit, 0, NUM_LEDS * 3);
    draw_bars_3(presDraw, CRGB::Green, CRGB::Yellow, CRGB::Red);
    
    drawAutoModeCursor(knob);
}

void handleAutoModeSensitivity(int knob) {
    if (userMode != 3 && userMode != 6 && userMode != 7) {
        sensitivity = knob * 4;
        pressureLimit = map(knob, 0, 3 * (NUM_LEDS - 1), (float)MAX_PRESSURE_LIMIT, 1);
    } else if (userMode == 3) {
        handleMode3Logic(knob);
    } else if (userMode == 6) {
        handleMode6Logic(knob);
    } else if (userMode == 7) {
        handleMode7Logic(knob);
    }
}

void handleEdgeDetection() {
    motorSpeed = 0;
    
    if (!inCooldown) {
        inCooldown = true;
        cooldownStart = millis();
        
        if (userMode == 2) {
            mode2CooldownTime = max(10, mode2CooldownTime - 3);
        } else if (userMode == 3) {
            progressMode3Sensitivity();
        } else if (userMode == 5) {
            mode5CooldownTime = min(120, mode5CooldownTime + 2);
        } else if (userMode == 6) {
            progressMode6Sensitivity();
            mode6CooldownTime = min(120, mode6CooldownTime + 2);
        } else if (userMode == 7) {
            progressMode7Sensitivity();
            mode7CooldownTime = max(10, mode7CooldownTime - 3);
        }
    }
}

void handleCooldownTiming() {
    unsigned long duration;
    
    switch (userMode) {
        case 1:
        case 3:
        case 4:
            duration = cooldown * 1000UL;
            break;
        case 2:
            duration = mode2CooldownTime * 1000UL;
            break;
        case 5:
            duration = mode5CooldownTime * 1000UL;
            break;
        case 6:
            duration = mode6CooldownTime * 1000UL;
            break;
        case 7:
            duration = mode7CooldownTime * 1000UL;
            break;
        default:
            duration = cooldown * 1000UL;
            break;
    }

    if (millis() - cooldownStart >= duration) {
        inCooldown = false;
    } else {
        motorSpeed = 0;
    }
}

void handleMotorControl(int deltaPressure) {
    if (userMode == 4 || userMode == 5 || userMode == 6 || userMode == 7) {
        float effectiveRange = (float)maxMotorSpeed - (float)MOTOR_MIN_RUNNING;
        float standardIncrement = (effectiveRange / ((float)FREQUENCY * (float)rampUp));
        
        float pressureRatio = constrain((float)deltaPressure / (float)pressureLimit, 0.0, 1.0);
        float aggressivePressureRatio = pow(pressureRatio, 2.5);
        
        if (pressureRatio > 0.3) {
            aggressivePressureRatio = 0.3 + (pressureRatio - 0.3) * 3.0;
            aggressivePressureRatio = constrain(aggressivePressureRatio, 0.0, 1.0);
        }
        
        float targetSpeed = (float)maxMotorSpeed * (1.0 - aggressivePressureRatio);
        
        if (targetSpeed > 0 && targetSpeed < MOTOR_MIN_RUNNING && MOTOR_MIN_RUNNING > 0) {
            targetSpeed = MOTOR_MIN_RUNNING;
        }
        
        if (motorSpeed < targetSpeed - (standardIncrement * 2.0)) {
            if (motorSpeed < MOTOR_MIN_RUNNING && motorSpeed > 0 && MOTOR_MIN_RUNNING > 0) {
                motorSpeed = MOTOR_MIN_RUNNING;
            } else {
                motorSpeed += standardIncrement;
            }
        } else {
            float speedDiff = abs(motorSpeed - targetSpeed);
            
            float maxChange;
            if (motorSpeed > targetSpeed) {
                maxChange = standardIncrement * 4.0;
            } else {
                maxChange = standardIncrement * 2.0;
            }
            
            if (speedDiff > maxChange) {
                motorSpeed += (motorSpeed < targetSpeed) ? maxChange : -maxChange;
            } else {
                motorSpeed = targetSpeed;
            }
        }
        
        if (motorSpeed == 0 && targetSpeed >= MOTOR_MIN_RUNNING && MOTOR_MIN_RUNNING > 0) {
            motorSpeed = MOTOR_MIN_RUNNING;
        }
    } else {
        float effectiveRange = (float)maxMotorSpeed - (float)MOTOR_MIN_RUNNING;
        autoState.motorIncrement = (effectiveRange / ((float)FREQUENCY * (float)rampUp));
        
        if (motorSpeed < maxMotorSpeed) {
            if (motorSpeed < MOTOR_MIN_RUNNING && motorSpeed > 0 && MOTOR_MIN_RUNNING > 0) {
                motorSpeed = MOTOR_MIN_RUNNING;
            } else {
                motorSpeed += autoState.motorIncrement;
            }
        }
    }
}

void drawAutoModeCursor(int knob) {
    if (userMode == 3) {
        int effectivePos = constrain(knob + autoState.mode3.progressionCount, 0, (3 * NUM_LEDS) - 1);
        draw_cursor_3(effectivePos, CRGB(50, 50, 200), CRGB::Blue, CRGB::Purple);
    } else if (userMode == 6) {
        int effectivePos = constrain(knob + autoState.mode6.progressionCount, 0, (3 * NUM_LEDS) - 1);
        draw_cursor_3(effectivePos, CRGB(50, 50, 200), CRGB::Blue, CRGB::Purple);
    } else if (userMode == 7) {
        int effectivePos = constrain(knob + autoState.mode7.progressionCount, 0, (3 * NUM_LEDS) - 1);
        draw_cursor_3(effectivePos, CRGB(50, 50, 200), CRGB::Blue, CRGB::Purple);
    } else {
        draw_cursor_3(knob, CRGB(50, 50, 200), CRGB::Blue, CRGB::Purple);
    }
}

void handleMode3Logic(int knob) {
    if (!autoState.mode3.initialized) {
        autoState.mode3.initialized = true;
        autoState.mode3.lastKnobPos = knob;
        autoState.mode3.progressionCount = 0;
        autoState.mode3.maxProgressions = 72;
    }
    
    if (knob != autoState.mode3.lastKnobPos) {
        autoState.mode3.progressionCount = 0;
        autoState.mode3.lastKnobPos = knob;
    }
    
    int effectiveKnobPos = knob + autoState.mode3.progressionCount;
    effectiveKnobPos = constrain(effectiveKnobPos, 0, 3 * (NUM_LEDS - 1));
    
    sensitivity = effectiveKnobPos * 4;
    pressureLimit = map(effectiveKnobPos, 0, 3 * (NUM_LEDS - 1), MAX_PRESSURE_LIMIT, 1);
}

void handleMode6Logic(int knob) {
    if (!autoState.mode6.initialized) {
        autoState.mode6.initialized = true;
        autoState.mode6.lastKnobPos = knob;
        autoState.mode6.progressionCount = 0;
        autoState.mode6.maxProgressions = 72;
    }
    
    if (knob != autoState.mode6.lastKnobPos) {
        autoState.mode6.progressionCount = 0;
        autoState.mode6.lastKnobPos = knob;
    }
    
    int effectiveKnobPos = knob + autoState.mode6.progressionCount;
    effectiveKnobPos = constrain(effectiveKnobPos, 0, 3 * (NUM_LEDS - 1));
    
    sensitivity = effectiveKnobPos * 4;
    pressureLimit = map(effectiveKnobPos, 0, 3 * (NUM_LEDS - 1), MAX_PRESSURE_LIMIT, 1);
}

void handleMode7Logic(int knob) {
    if (!autoState.mode7.initialized) {
        autoState.mode7.initialized = true;
        autoState.mode7.lastKnobPos = knob;
        autoState.mode7.progressionCount = 0;
        autoState.mode7.maxProgressions = 72;
    }
    
    if (knob != autoState.mode7.lastKnobPos) {
        autoState.mode7.progressionCount = 0;
        autoState.mode7.lastKnobPos = knob;
    }
    
    int effectiveKnobPos = knob + autoState.mode7.progressionCount;
    effectiveKnobPos = constrain(effectiveKnobPos, 0, 3 * (NUM_LEDS - 1));
    
    sensitivity = effectiveKnobPos * 4;
    pressureLimit = map(effectiveKnobPos, 0, 3 * (NUM_LEDS - 1), MAX_PRESSURE_LIMIT, 1);
}

void progressMode3Sensitivity() {
    autoState.mode3.progressionCount = min(autoState.mode3.maxProgressions, autoState.mode3.progressionCount + 1);
}

void progressMode6Sensitivity() {
    autoState.mode6.progressionCount = min(autoState.mode6.maxProgressions, autoState.mode6.progressionCount + 1);
}

void progressMode7Sensitivity() {
    autoState.mode7.progressionCount = min(autoState.mode7.maxProgressions, autoState.mode7.progressionCount + 1);
}

void run_opt_speed() {
    int knob = encLimitRead(0, NUM_LEDS - 1);
    
    if (knob == 0) {
        baseMotorSpeed = 0;
    } else {
        baseMotorSpeed = map(knob, 1, NUM_LEDS - 1, (float)MOTOR_MIN_RUNNING, (float)MOT_MAX);
    }
    
    motorSpeed = applyMotorPattern(baseMotorSpeed);
    setMotorSpeed((int)motorSpeed);
    maxMotorSpeed = baseMotorSpeed;
    
    static int visRamp = 0;
    visRamp = (visRamp <= FREQUENCY * NUM_LEDS - 1) ? visRamp + 16 : 0;
    draw_bars_3(map(visRamp, 0, (NUM_LEDS - 1) * FREQUENCY, 0, knob), CRGB::Green, CRGB::Green, CRGB::Green);
}

void run_opt_rampspd() {
    long encVal = myEnc.read();
    if (encVal > 10 * 4) myEnc.write(10 * 4);
    else if (encVal < 0) myEnc.write(0);
    int knobPos = constrain(encVal / 4, 0, 10);
    
    int knob = 10 + (knobPos * 5);
    rampUp = knob;
    
    static unsigned long lastUpdate = 0;
    static int ringPos = 0;
    
    if (millis() - lastUpdate > (rampUp * 10)) {
        ringPos = (ringPos + 1) % NUM_LEDS;
        lastUpdate = millis();
    }
    
    for (int i = 0; i < NUM_LEDS; i++) {
        int distance = min(abs(i - ringPos), NUM_LEDS - abs(i - ringPos));
        uint8_t brightness = map(distance, 0, NUM_LEDS/2, 255, 0);
        leds[i] = CHSV(160, 255, brightness);
    }
    
    if (knobPos < NUM_LEDS) {
        leds[knobPos] = CRGB::White;
    }
}

void run_opt_beep() {
    int knobPos = encLimitRead(0, NUM_LEDS - 1);
    
    ledBrightness = map(knobPos, 0, NUM_LEDS - 1, 10, 255);
    FastLED.setBrightness(ledBrightness);
    
    int brightnessPos = knobPos;
    
    for (int i = 0; i <= brightnessPos; i++) {
        uint8_t brightness = map(i, 0, NUM_LEDS - 1, 50, 255);
        leds[i] = CHSV(64, 255, brightness);
    }
    
    for (int i = brightnessPos + 1; i < NUM_LEDS; i++) {
        leds[i] = CRGB::Black;
    }
    
    leds[brightnessPos] = CRGB::White;
}

void run_opt_pres() {
    int p = map(analogRead(BUTTPIN), 0, ADC_MAX, 0, NUM_LEDS - 1);
    draw_cursor(p, CRGB::Cyan);
}

void run_opt_userModeChange() {
    int position = encLimitRead(1, userModeTotal);    
    int ledPos = constrain(position - 1, 0, userModeTotal - 1);
    
    static unsigned long lastUpdate = 0;
    static float pulsePhase = 0.0;
    
    if (millis() - lastUpdate > 50) {
        pulsePhase += 0.15;
        if (pulsePhase > 2.0 * PI) pulsePhase = 0.0;
        lastUpdate = millis();
    }
    
    uint8_t brightness = (sin(pulsePhase) * 0.3 + 0.7) * 255;
    CRGB pulsingYellow = CHSV(64, 255, brightness);
    
    draw_cursor(ledPos, pulsingYellow);
    
    if (userMode != position) {
        userMode = position;
        EEPROM.update(EEPROM_USERMODE_ADDR, userMode);
    }
}

uint8_t check_button() {
    static bool lastBtn = ENC_SW_DOWN;
    static unsigned long keyDownTime = 0;
    uint8_t btnState = BTN_NONE;
    bool thisBtn = digitalRead(ENC_SW);

    if (thisBtn == ENC_SW_DOWN && lastBtn == ENC_SW_UP) {
        keyDownTime = millis();
    }

    if (thisBtn == ENC_SW_UP && lastBtn == ENC_SW_DOWN) {
        unsigned long pressDuration = millis() - keyDownTime;
        if (pressDuration >= V_LONG_PRESS_MS) {
            btnState = BTN_V_LONG;
        } else if (pressDuration >= LONG_PRESS_MS) {
            btnState = BTN_LONG;
        } else {
            btnState = BTN_SHORT;
        }
    }

    lastBtn = thisBtn;
    return btnState;
}

void run_state_machine(uint8_t state) {
    switch (state) {
        case MANUAL: run_manual(); break;
        case AUTO: run_auto(); break;
        case OPT_SPEED: run_opt_speed(); break;
        case OPT_RAMPSPD: run_opt_rampspd(); break;
        case OPT_COOLDOWN: run_opt_cooldown(); break;
        case OPT_BEEP: run_opt_beep(); break;
        case OPT_PRES: run_opt_pres(); break;
        case OPT_USER_MODE: run_opt_userModeChange(); break;
        case OPT_PATTERN: run_opt_pattern(); break;
        default: run_manual(); break;
    }
}

uint8_t set_state(uint8_t btnState, uint8_t state) {
    if (btnState == BTN_NONE) return state;
    
    if (btnState == BTN_V_LONG) {
        fill_gradient_RGB(leds, 0, CRGB::Black, NUM_LEDS - 1, CRGB::Black);
        FastLED.show();
        analogWrite(MOTPIN, 0);
        beep_motor(2093, 1396, 1047);
        analogWrite(MOTPIN, 0);
        while (!digitalRead(ENC_SW)) delay(1);
        beep_motor(1047, 1396, 2093);
        return MANUAL;
    }
    
    if (btnState == BTN_SHORT) {
        switch (state) {
            case MANUAL:
                myEnc.write(sensitivity);
                motorSpeed = 0;
                inCooldown = false;
                
                if (userMode == 2) mode2CooldownTime = 120;
                if (userMode == 5) mode5CooldownTime = 2;
                if (userMode == 6) mode6CooldownTime = 2;
                if (userMode == 7) mode7CooldownTime = 120;
                return AUTO;
                
            case AUTO:
                myEnc.write(0);
                motorSpeed = 0;
                EEPROM.update(EEPROM_SENSITIVITY_ADDR, sensitivity);
                return MANUAL;
                
            case OPT_USER_MODE:
                myEnc.write(((rampUp - 10) / 5) * 4);
                return OPT_RAMPSPD;
                
            case OPT_RAMPSPD:
                myEnc.write(((cooldown - 10) / 5) * 4);
                EEPROM.update(EEPROM_RAMP_SPEED_ADDR, rampUp);
                return OPT_COOLDOWN;
                
            case OPT_COOLDOWN:
                myEnc.write(map(maxMotorSpeed, 0, 255, 0, (NUM_LEDS - 1) * 4));
                EEPROM.update(EEPROM_COOLDOWN_ADDR, cooldown);
                return OPT_SPEED;
                
            case OPT_SPEED:
                myEnc.write(motorPattern * 4);
                EEPROM.update(EEPROM_MAX_SPEED_ADDR, maxMotorSpeed);
                motorSpeed = 0;
                analogWrite(MOTPIN, motorSpeed);
                return OPT_PATTERN;
                
             case OPT_PATTERN:
                motorSpeed = 0;
                analogWrite(MOTPIN, 0);
                myEnc.write(0);
                EEPROM.update(EEPROM_PATTERN_ADDR, motorPattern);
                return OPT_PRES;
                
            case OPT_PRES:
                myEnc.write(map(ledBrightness, 10, 255, 0, (NUM_LEDS - 1) * 4));
                return OPT_BEEP;
                
            case OPT_BEEP:
                myEnc.write(userMode * 4);
                EEPROM.update(EEPROM_BRIGHTNESS_ADDR, ledBrightness);
                return OPT_USER_MODE;
        }
    }
    
    if (btnState == BTN_LONG) {
        switch (state) {
            case MANUAL:
            case AUTO:
                motorSpeed = 0;
                analogWrite(MOTPIN, 0);
                myEnc.write(userMode * 4);
                return OPT_USER_MODE;
                
            case OPT_USER_MODE:
                inCooldown = false;
                EEPROM.update(EEPROM_USERMODE_ADDR, userMode);
                
                if (userMode == 2) mode2CooldownTime = 120;
                if (userMode == 3) autoState.mode3.initialized = false;
                if (userMode == 5) mode5CooldownTime = 2;
                if (userMode == 6) {
                    autoState.mode6.initialized = false;
                    mode6CooldownTime = 2;
                }
                if (userMode == 7) {
                    autoState.mode7.initialized = false;
                    mode7CooldownTime = 120;
                }
                
                myEnc.write(0);
                return AUTO;
                
            default:
                motorSpeed = 0;
                analogWrite(MOTPIN, 0);
                myEnc.write(0);
                
                switch (state) {
                    case OPT_RAMPSPD: EEPROM.update(EEPROM_RAMP_SPEED_ADDR, rampUp); break;
                    case OPT_COOLDOWN: EEPROM.update(EEPROM_COOLDOWN_ADDR, cooldown); break;
                    case OPT_SPEED: EEPROM.update(EEPROM_MAX_SPEED_ADDR, maxMotorSpeed); break;
                    case OPT_PATTERN: EEPROM.update(EEPROM_PATTERN_ADDR, motorPattern); break;
                    case OPT_BEEP: EEPROM.update(EEPROM_BRIGHTNESS_ADDR, ledBrightness); break;
                }
                return MANUAL;
        }
    }
    
    return MANUAL;
}

//=======Main Loop=============================
void loop() {
    static int sampleTick = 0;
    
    if (millis() % period == 0) {
        delay(1);

        sampleTick++;
        if (sampleTick % RA_TICK_PERIOD == 0) {
            raPressure.addValue(pressure);
            averagePressure = raPressure.getAverage();
        }

        pressure = 0;
        for (uint8_t i = OVERSAMPLE; i; --i) {
            pressure += analogRead(BUTTPIN);
            if (i) delay(1);
        }

        fadeToBlackBy(leds, NUM_LEDS, 20);
        uint8_t btnState = check_button();
        state = set_state(btnState, state);
        run_state_machine(state);
        FastLED.show();

        if (pressure > 4030) beep_motor(2093, 2093, 2093);
    }
}
