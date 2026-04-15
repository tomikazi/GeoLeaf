#include <ESPGizmo.h>
#include <ESPGizmoDefault.h>
#include <WebSocketsServer.h>

#include <Bounce2.h>
#include <FS.h>

#include <FastLED.h>

#define LED_LIGHTS      "GeoLeaf"
#define SW_UPDATE_URL   "http://iot.vachuska.com/GeoLeaf.ino.bin"
#define SW_VERSION      "2026.03.31.001"

#define STATE      "/cfg/state"
#define FAVS       "/cfg/favs"
#define LED_CFG    "/cfg/leds"

#define MIC_PIN    A0
#define LED_PIN    D6

#define LED_COUNT               504
#define LED_TYPE                WS2812B
#define COLOR_ORDER             GRB
#define BRIGHTNESS              96
#define FRAMES_PER_SECOND       60

// ESP8266 + WS2812B: keep WiFi responsive by capping LED output rate.
#ifndef LED_FPS
#define LED_FPS                 30
#endif

CRGB leds[LED_COUNT];

typedef struct StripRec Strip;

// Pattern renderer function type.
typedef void (*Renderer)(Strip *);

// Pattern record
typedef struct Pattern {
    const char *name;
    Renderer renderer;
    int32_t  huePause;
    int32_t  renderPause;
    boolean  soundReactive;
    boolean  favorite;
} Pattern;

typedef enum {
    NOT_RANDOM,
    ALL,
    FAVORITES,
    SOUND_REACTIVE,
    NOT_SOUND_REACTIVE
} RandomMode;

uint8_t favCount = 0;

struct StripRec {
    bool on;
    CRGB color;
    uint8_t brightness;
    uint8_t outBrightness;
    uint8_t fadeFrom;
    uint8_t fadeTo;
    uint32_t fadeStartMs;
    uint16_t fadeDurationMs;
    CRGB *leds;
    Pattern *pattern;
    uint8_t hue;
    uint16_t count;
    CLEDController *ctl;
    CRGBPalette16 currentPalette;
    CRGBPalette16 targetPalette;
    TBlendType currentBlending;
    RandomMode randomMode;
    uint32_t th, tb, tp, t0, t1, t2, t3, t4;
    byte *data;
};

byte data[LED_COUNT];

Strip strip = {
        .on = true, .color = CRGB::Red, .brightness = BRIGHTNESS,
        .outBrightness = BRIGHTNESS, .fadeFrom = BRIGHTNESS, .fadeTo = BRIGHTNESS, .fadeStartMs = 0, .fadeDurationMs = 0,
        .leds = &leds[0], .pattern = NULL, .hue = 0, .count = LED_COUNT, .ctl = NULL,
        .currentPalette = CRGBPalette16(PartyColors_p), .targetPalette = CRGBPalette16(PartyColors_p),
        .currentBlending = LINEARBLEND, .randomMode = NOT_RANDOM,
        .th = 0, .tb = 0, .tp = 0, .t0 = 0, .t1 = 0, .t2 = 0, .t3 = 0, .t4 = 0, .data = data
};

static WebSocketsServer wsServer(81);

// For moving averages
uint32_t mat = 0;
uint32_t nmat = 0;
uint32_t smat = 0;

uint16_t minv, maxv;
uint8_t n1, n2, n3, peakdelta, peakmax;

// Sample average, max and peak detection
uint16_t baseavg = 0;
uint16_t sampleavg = 0;
uint16_t samplepeak = 0;
uint16_t oldsample = 0;
uint16_t noiselimit = 0;
bool buddySilent = false;

#define SLEEP_TIMEOUT   30*60000
uint32_t sleepTime = 0;
uint32_t sleepDimmer = 100;

#define EVERY_X_MILLIS(T, N)  if (T < millis()) { T = millis() + N;

static uint32_t nextLedFrameAt = 0;

static void startBrightnessFade(Strip *strip, uint8_t target, uint16_t durationMs) {
    strip->fadeFrom = strip->outBrightness;
    strip->fadeTo = target;
    strip->fadeStartMs = millis();
    strip->fadeDurationMs = durationMs;
}

static void updateBrightnessFade(Strip *strip, uint32_t now) {
    if (strip->fadeDurationMs == 0) {
        strip->outBrightness = strip->fadeTo;
        return;
    }

    const uint32_t elapsed = now - strip->fadeStartMs;
    if (elapsed >= strip->fadeDurationMs) {
        strip->outBrightness = strip->fadeTo;
        strip->fadeDurationMs = 0;
        return;
    }

    const int32_t from = (int32_t)strip->fadeFrom;
    const int32_t to = (int32_t)strip->fadeTo;
    const int32_t diff = to - from;
    const int32_t b = from + (diff * (int32_t)elapsed) / (int32_t)strip->fadeDurationMs;
    strip->outBrightness = (uint8_t)constrain(b, 0, 255);
}

static uint8_t computeOutputBrightness(const Strip *strip) {
    uint32_t b = strip->outBrightness;
    if (sleepDimmer < 100) {
        b = (sleepDimmer * b) / 100;
    }
    return (uint8_t)b;
}

static void showLEDsCapped(Strip *strip) {
    const uint32_t frameMs = (LED_FPS > 0) ? (1000UL / (uint32_t)LED_FPS) : 0;
    if (frameMs == 0) {
        const uint8_t target = strip->on ? strip->brightness : 0;
        strip->fadeTo = target;
        updateBrightnessFade(strip, millis());
        strip->ctl->showLeds(computeOutputBrightness(strip));
        return;
    }

    const uint32_t now = millis();
    if ((int32_t)(now - nextLedFrameAt) >= 0) {
        nextLedFrameAt = now + frameMs;
        const uint8_t target = strip->on ? strip->brightness : 0;
        if (strip->fadeDurationMs == 0 && strip->fadeTo != target) {
            strip->fadeTo = target;
            strip->outBrightness = target;
        }
        updateBrightnessFade(strip, now);
        if (!strip->on && strip->outBrightness == 0) {
            fill_solid(strip->leds, strip->count, CRGB::Black);
        }
        strip->ctl->showLeds(computeOutputBrightness(strip));
    }
}

// LED Patterns
#include "simple.h"
#include "fire.h"
#include "noise.h"
#include "plasma.h"
#include "blendwave.h"
#include "dotBeat.h"
#include "pixels.h"
#include "ripple.h"
#include "matrix.h"
#include "pixel.h"
#include "onesine.h"
#include "rainbowg.h"
#include "besin.h"
#include "fillnoise.h"
#include "plasmasr.h"
#include "rainbowbit.h"
#include "firesr.h"
#include "splitfiresr.h"
#include "pacifica.h"
#include "twinklefox.h"
#include "murica.h"

extern void setupGestures();
extern void handleGesture();
extern uint8_t gestureError;

void setup() {
    gizmo.beginSetup(LED_LIGHTS, SW_VERSION, "gizmo123");
    gizmo.setUpdateURL(SW_UPDATE_URL, onUpdate);

    gizmo.httpServer()->on("/on", HTTP_OPTIONS, handleOn);
    gizmo.httpServer()->on("/on", HTTP_GET, handleOn);
    gizmo.httpServer()->on("/off", HTTP_OPTIONS, handleOff);
    gizmo.httpServer()->on("/off", HTTP_GET, handleOff);
    gizmo.httpServer()->on("/power", HTTP_OPTIONS, handlePowerState);
    gizmo.httpServer()->on("/power", HTTP_GET, handlePowerState);
    gizmo.httpServer()->on("/leds", handleLEDConfig);
    gizmo.setupWebRoot();
    setupWebSocket();

    gizmo.setCallback(mqttCallback);
    gizmo.addTopic("%s/power");
    gizmo.addTopic("%s/rgb");
    gizmo.addTopic("%s/brightness");
    gizmo.addTopic("%s/effect");

    setupLED();
    setupGestures();
    setupSampler();

    gizmo.endSetup();
    gizmo.led(false);
}

void setupLED() {
    FastLED.setMaxPowerInVoltsAndMilliamps(5, 8000);

    strip.ctl = &FastLED.addLeds<LED_TYPE, LED_PIN, COLOR_ORDER>(leds, strip.count).setCorrection(TypicalLEDStrip);
    fadeToBlackBy(leds, strip.count, 255);
    strip.ctl->showLeds(strip.brightness);
    strip.pattern = findPattern("glitter");

    loadState();
    loadFavorites();
    loadLEDConfig();

    // Initialize output brightness ramp to current state after loading config.
    strip.fadeDurationMs = 0;
    strip.fadeTo = strip.on ? strip.brightness : 0;
    strip.outBrightness = strip.fadeTo;
}

void setupWebSocket() {
    wsServer.begin();
    wsServer.onEvent(webSocketEvent);
    Serial.println("WebSocket server setup.");
}

// Common CORS headers
void sendCorsHeaders() {
    gizmo.httpServer()->sendHeader("Access-Control-Allow-Origin", "*"); // Adjust for production
    gizmo.httpServer()->sendHeader("Access-Control-Allow-Methods", "GET, OPTIONS");
    gizmo.httpServer()->sendHeader("Access-Control-Allow-Headers", "Content-Type");
    gizmo.httpServer()->sendHeader("Access-Control-Max-Age", "86400");
}

void handleOptions() {
    sendCorsHeaders();
    gizmo.httpServer()->send(204); // No Content for OPTIONS
}

void handleOn() {
    handlePower(true);
}

void handleOff() {
    handlePower(false);
}

void handlePower(bool on) {
    sendCorsHeaders();
    processCallback("/power", on ? "on" : "off", &strip);
    gizmo.httpServer()->send(200, "text/plain", on ? "on" : "off");
}

void handlePowerState() {
    sendCorsHeaders();
    gizmo.httpServer()->send(200, "text/plain", strip.on ? "on" : "off");
}

void handleLEDConfig() {
    char num[8];
    strncpy(num, gizmo.httpServer()->arg("count").c_str(), 7);
    int count = atoi(num);
    if (count) {
        strip.count = count;
    }
    Serial.printf("Reconfiguring to use %d LEDS\n", count);
    gizmo.httpServer()->send(200, "text/html", num);
    saveLEDConfig();
    gizmo.scheduleRestart();
}

// Gesture helpers
void onOff(boolean on) {
    Serial.println("onOff");
    const char *cmd = on ? "on" : "off";
    processCallback("/power", cmd, &strip);
}

void nextRandomPattern(RandomMode mode) {
    strip.randomMode = mode;
    strip.pattern = randomPattern(&strip);
}

void selectEffect() {
    Serial.println("select");
    strip.randomMode = NOT_RANDOM;
    saveState();
    broadcastState(false);
    showStatusIndicator();
}

void skipEffectAll() {
    Serial.println("skipAll");
    strip.t0 = millis();
    nextRandomPattern(ALL);
    saveState();
    broadcastState(false);
    showStatusIndicator();
}

void skipEffectFavorites() {
    Serial.println("skipFavorites");
    strip.t0 = millis();
    nextRandomPattern(FAVORITES);
    saveState();
    broadcastState(false);
    showStatusIndicator();
}

void publishState(const char *topic, const char *value) {
    char stateTopic[64];
    snprintf(stateTopic, 64, "%%s/%s", topic);
    gizmo.publish(stateTopic, (char *) value, true);
}

// Command processors
void processOnOff(const char *value, Strip *strip) {
    strip->on = !strcmp(value, "on");
    startBrightnessFade(strip, strip->on ? strip->brightness : 0, 1000);
    publishState("state", strip->on ? "on" : "off");
}


CRGB colorFromCSS(const char *css) {
    char tmp[32];
    strncpy(tmp, css, 32);
    uint8_t r, g, b;
    b = strtol(tmp + 5, NULL, 16);
    tmp[5] = '\0';
    g = strtol(tmp + 3, NULL, 16);
    tmp[3] = '\0';
    r = strtol(tmp + 1, NULL, 16);
    return CRGB(r, g, b);
}

CRGB colorFromCSV(const char *csv) {
    char tmp[32];
    strncpy(tmp, csv, 32);
    uint8_t r, g, b;
    char *p = strtok(tmp, ",");
    r = p ? atoi(p) : 0;
    p = strtok(NULL, ",");
    g = p ? atoi(p) : 0;
    p = strtok(NULL, ",");
    b = p ? atoi(p) : 0;
    return CRGB(r, g, b);
}

void processColor(const char *value, Strip *strip, boolean turnOn) {
    strip->on = turnOn;
    if (value[0] == '#') {
        strip->color = colorFromCSS(value);
    } else {
        strip->color = colorFromCSV(value);
    }
    publishState("rgb/state", value);
}

void processBrightness(const char *value, Strip *strip) {
    strip->brightness = atoi(value);
    strip->on = strip->brightness != 0;
    startBrightnessFade(strip, strip->on ? strip->brightness : 0, 1000);
    publishState("brightness/state", value);
}

RandomMode randomMode(const char *name) {
    return !strcmp(name, "random") ? ALL :
           !strcmp(name, "fav_random") ? FAVORITES :
           !strcmp(name, "sr_random") ? SOUND_REACTIVE :
           !strcmp(name, "nsr_random") ? NOT_SOUND_REACTIVE : NOT_RANDOM;
}

void processEffect(const char *value, Strip *strip, boolean turnOn) {
    strip->on = turnOn;
    strip->randomMode = randomMode(value);
    if (strip->randomMode == NOT_RANDOM) {
        strip->pattern = findPattern(value);
    } else {
        strip->pattern = randomPattern(strip);
    }
    publishState("effect/state", strip->pattern->name);
}

void processCallback(const char *topic, const char *value, Strip *strip) {
    if (strstr(topic, "/rgb")) {
        processColor(value, strip, true);
    } else if (strstr(topic, "/brightness")) {
        processBrightness(value, strip);
    } else if (strstr(topic, "/effect")) {
        processEffect(value, strip, true);
    } else if (strstr(topic, "/fav")) {
        strip->pattern->favorite = !strip->pattern->favorite;
        saveFavorites();
        if (!strip->pattern->favorite) {
            strip->pattern = randomPattern(strip);
        }
    } else if (strstr(topic, "/power")) {
        processOnOff(value, strip);
    }
    saveState();
    broadcastState(false);
}

void mqttCallback(char *topic, uint8_t *payload, unsigned int length) {
    char value[64];
    value[0] = '\0';
    strncat(value, (char *) payload, length);

    Serial.printf("%s: %s\n", topic, value);

    if (strstr(topic, "/rgb") || strstr(topic, "/brightness") || strstr(topic, "/effect") || strstr(topic, "/power")  || strstr(topic, "/fav")) {
        processCallback(topic, value, &strip);

    } else if (strstr(topic, "/sleep")) {
        sleepTime = !strcmp(value, "on") ? (millis() + SLEEP_TIMEOUT) : 0;

    } else {
        gizmo.handleMQTTMessage(topic, value);
    }
}

void webSocketEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
    switch (type) {
        case WStype_DISCONNECTED:
            Serial.printf("[%u] Disconnected.\n", num);
            break;
        case WStype_CONNECTED:
            Serial.printf("[%u] Connected.\n", num);
            break;
        case WStype_TEXT:
            char cmd[128];
            cmd[0] = '\0';
            strncat(cmd, (char *) payload, length);
            handleWsCommand(cmd);
            break;

        default:
            Serial.printf("Unhandled message type\n");
            break;
    }
}

void handleWsCommand(char *cmd) {
    char *t = strtok(cmd, "&");
    char *m = strtok(NULL, "&");

    if (strcmp(t, "get")) {
        mqttCallback(t, (uint8_t *) m, strlen(m));
    }
    broadcastState(!strcmp(m, "all") || strstr(t, "/fav"));
}

#define STATUS \
    "{\"on\": %s,\"rgb\": \"#%06X\",\"brightness\": %d,\"effect\": \"%s\",%s\"sleep\": %lu,\"name\": \"%s\",\"version\":\"" SW_VERSION "\"}"

void broadcastState(boolean all) {
    char state[1024], favs[512];
    state[0] = '\0';
    favs[0] = '\0';

    if (all) {
        favorites(favs);
    }

    Strip *s = &strip;
    snprintf(state, 1023, STATUS, s->on ? "true" : "false",
             s->color.red << 16 | s->color.green << 8 | s->color.blue, s->brightness,
             s->pattern ? s->pattern->name : "solid", favs, sleepTime ? (sleepTime - millis()) / 1000 : 0,
             gizmo.getHostname());
    wsServer.broadcastTXT(state);
}

void onUpdate() {
    processEffect((char *) "glitter", &strip, true);
}

#define STATUS_TIMEOUT 2000
long unsigned int statusTimeout = 0;

void showStatusIndicator() {
    statusTimeout = millis() + STATUS_TIMEOUT;
}

void handleStatusIndicator(Strip *strip) {
    if (statusTimeout && statusTimeout > millis()) {
        CRGB c = strip->randomMode == FAVORITES ? CRGB::Green :
                (strip->randomMode == ALL ? CRGB::Blue : CRGB::Red);
        for (int i = 0; i < 21; i++) {
            strip->leds[i] = c;
        }
    } else {
        statusTimeout = 0;
    }
//    strip->leds[0] = WiFi.status() != WL_CONNECTED ? CRGB::Red : strip->leds[0];
}

void handleLEDs(Strip *strip) {
    if (strip->on && strip->pattern) {
        uint32_t renderPause = strip->pattern->renderPause > 0 ? strip->pattern->renderPause : -strip->pattern->renderPause;

        if (strip->pattern->renderPause > 0) {
            EVERY_X_MILLIS(strip->tb, 20)
                uint8_t maxChanges = 24;
                nblendPaletteTowardPalette(strip->currentPalette, strip->targetPalette, maxChanges);
            }
        }

        if (strip->pattern->huePause > 0) {
            EVERY_X_MILLIS(strip->th, strip->pattern->huePause)
                strip->hue++; // slowly cycle the "base color" through the rainbow
            }
        }

        EVERY_X_MILLIS(strip->t1, renderPause)
            strip->pattern->renderer(strip);
            handleStatusIndicator(strip);
        }
    } else {
        if (strip->on) {
            eblend(strip, strip->color, 0, strip->count);
        } else if (strip->outBrightness == 0) {
            eblend(strip, CRGB::Black, 0, strip->count);
        } else {
            // Fade-out in progress: preserve last pixels so the brightness ramp is visible.
        }
//        strip->leds[0] = WiFi.status() != WL_CONNECTED ? CRGB::Red : strip->leds[0];
    }

    // Change the target palette to a 'related colours' palette every 5 seconds.
    EVERY_X_MILLIS(strip->tp, 5000)
        // This is the base colour. Other colours are within 16 hues of this. One color is 128 + baseclr.
        if (strip->pattern->renderPause > 0) {
            uint8_t baseclr = random8();
            strip->targetPalette = CRGBPalette16(
                    CHSV(baseclr + random8(64), 255, random8(128, 255)),
                    CHSV(baseclr + random8(64), 255, random8(128, 255)),
                    CHSV(baseclr + random8(64), 192, random8(128, 255)),
                    CHSV(baseclr + random8(64), 255, random8(128, 255)));
        }
    }

    EVERY_X_MILLIS(strip->t0, 30000)
        if (strip->randomMode != NOT_RANDOM) {
            strip->pattern = randomPattern(strip);
        }
        broadcastState(false);
    }
}

#define SLEEP_FADE_DURATION 60000

void handleSleep() {
    if (sleepTime && sleepTime < millis()) {
        strip.on = false;
        sleepTime = 0;
        sleepDimmer = 100;

    } else if (sleepTime && (sleepTime - millis()) < SLEEP_FADE_DURATION) {
        sleepDimmer = (sleepTime - millis()) / 600;
    }
}

void setupSampler() {
    pinMode(MIC_PIN, INPUT);

    minv = 4;
    maxv = 32;
    n1 = 4;
    n2 = 2;
    n3 = 7;
    peakmax = 190;
    peakdelta = 16;
    noiselimit = 2400;
}

void handleSamples() {
    uint16_t v = analogRead(MIC_PIN);
    uint16_t av = nmat;
//    Serial.println(v);

    if (v < noiselimit) {
        if (buddySilent) {
            samplepeak = 0;
            sampleavg = sampleavg/32;
        }
    } else {
        mat = mat + v - (mat >> n1);
        baseavg = mat >> n1;
        uint16_t av = abs(v - baseavg);

        if (av < minv) {
            av = 0;
        } else if (av > maxv) {
            av = maxv;
        }

        av = map(av, 0, maxv, 0, 255);

        smat = smat + av - (smat >> n3);
        buddySilent = (smat >> n3) <= minv;

        if (buddySilent) {
            samplepeak = false;
            sampleavg = sampleavg / 32;
            oldsample = 0;
        } else {
            // Allow n2 to be 0, which means sampleavg == av;
            if (n2) {
                nmat = nmat + av - (nmat >> n2);
                sampleavg = nmat >> n2;
            } else {
                nmat = av;
                sampleavg = av;
            }

            samplepeak = oldsample > peakmax && av < (peakmax - peakdelta);
            oldsample = av;
        }

        gizmo.led(!buddySilent);
    }
    Serial.printf("255, %d, %d, %d, %d, %d, %d\n", av, sampleavg, samplepeak * -30, v, buddySilent ? -100 : 100, 10*(smat >> n3) - 10*minv);
}

void loop() {
    if (gizmo.isNetworkAvailable(finishWiFiConnect)) {
    }

    wsServer.loop();
    yield();

    EVERY_N_MILLIS(250) {
        if (!gestureError) {
            handleGesture();
        }
    }

    EVERY_N_SECONDS(1) {
        handleSleep();
    }

    handleLEDs(&strip);
    showLEDsCapped(&strip);
    yield();
}

void finishWiFiConnect() {
    publishState("state", strip.on ? "on" : "off");
    Serial.printf("%s is ready\n", LED_LIGHTS);
}

void loadLEDConfig() {
    File f = SPIFFS.open(LED_CFG, "r");
    if (f) {
        char num[8];
        int l = f.readBytesUntil('|', num, 7);
        num[l] = '\0';
        int count = atoi(num);
        if (count) {
            strip.count = count;
        }
        f.close();
    }
}

void saveLEDConfig() {
    File f = SPIFFS.open(LED_CFG, "w");
    if (f) {
        f.printf("%d|\n", strip.count);
        f.close();
    }
}

void loadState() {
    File f = SPIFFS.open(STATE, "r");
    if (f) {
        char field[32];
        int l = f.readBytesUntil('|', field, 32);
        field[l] = '\0';
        strip.on = !strcmp(field, "on");

        l = f.readBytesUntil('|', field, 32);
        field[l] = '\0';
        processColor(field, &strip, strip.on);

        l = f.readBytesUntil('|', field, 7);
        field[l] = '\0';
        strip.brightness = atoi(field);

        l = f.readBytesUntil('\n', field, 32);
        field[l] = '\0';
        strip.pattern = NULL;
        if (strcmp(field, "none")) {
            processEffect(field, &strip, strip.on);
        }

    } else {
        strip.pattern = findPattern("gradient");
    }
}

const char *effect(Strip *s) {
    return s->randomMode == ALL ? "random" :
           s->randomMode == FAVORITES ? "fav_random" :
           s->randomMode == SOUND_REACTIVE ? "sr_random" :
           s->randomMode == NOT_SOUND_REACTIVE ? "nsr_random" :
           s->pattern ? s->pattern->name : "solid";
}

void saveState() {
    File f = SPIFFS.open(STATE, "w");
    if (f) {
        f.printf("%s|%d,%d,%d|%d|%s\n", strip.on ? "on" : "off",
                 strip.color.red, strip.color.green, strip.color.blue, strip.brightness, effect(&strip));
        f.close();
    }
}

// Setup a catalog of the different patterns.
Pattern patterns[] = {
        Pattern{.name = "glitter", .renderer = glitter, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "confetti", .renderer = confetti, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "cycle", .renderer = cycle, .huePause = 200, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "rainbow", .renderer = rainbow, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "rainbowg", .renderer = rainbowWithGlitter, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "pride", .renderer = pride, .huePause = 20, .renderPause = 10, .soundReactive = false, .favorite = false},
        Pattern{.name = "sinelon", .renderer = sinelon, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "juggle", .renderer = juggle, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "bpm", .renderer = bpm, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "fire", .renderer = fire, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "noise", .renderer = noise, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = true},
        Pattern{.name = "blendwave", .renderer = blendwave, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "dotbeat", .renderer = dotBeat, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "plasma", .renderer = plasma, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = true},
        Pattern{.name = "gradient", .renderer = gradient, .huePause = 200, .renderPause = 20, .soundReactive = false, .favorite = true},
        Pattern{.name = "vibrancy", .renderer = vibrancy, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "pacifica", .renderer = pacifica, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = true},
        Pattern{.name = "embers", .renderer = embers, .huePause = 20, .renderPause = -10, .soundReactive = false, .favorite = false},
        Pattern{ .name = "murica",   .renderer = murica, .huePause = 200, .renderPause = 10, .soundReactive = false, .favorite = true},
        Pattern{.name = "twinklefairy", .renderer = twinklefairy, .huePause = 20, .renderPause = -10, .soundReactive = false, .favorite = false},
        Pattern{.name = "twinkleplain", .renderer = twinkleplain, .huePause = 20, .renderPause = -10, .soundReactive = false, .favorite = false},
        Pattern{.name = "twinklefox", .renderer = twinklefox, .huePause = 20, .renderPause = -10, .soundReactive = false, .favorite = false},

//        Pattern{.name = "sr_rawaudio", .renderer = rawaudio, .huePause = 20, .renderPause = -10, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_pixel", .renderer = pixel, .huePause = 2000, .renderPause = 0, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_pixels", .renderer = pixels, .huePause = 2000, .renderPause = 30, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_ripple", .renderer = ripple, .huePause = 2000, .renderPause = 20, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_matrix", .renderer = matrixDown, .huePause = 2000, .renderPause = 40, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_matrixup", .renderer = matrixUp, .huePause = 2000, .renderPause = 40, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_onesine", .renderer = onesine, .huePause = 2000, .renderPause = 30, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_fire", .renderer = firesr, .huePause = 2000, .renderPause = 5, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_splitfire", .renderer = splitfiresr, .huePause = 2000, .renderPause = 5, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_rainbowg", .renderer = rainbowg, .huePause = 2000, .renderPause = 10, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_rainbowbit", .renderer = rainbowbit, .huePause = 2000, .renderPause = 10, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_besin", .renderer = besin, .huePause = 2000, .renderPause = 20, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_fillnoise", .renderer = fillnoise, .huePause = 2000, .renderPause = 20, .soundReactive = true, .favorite = false},
//        Pattern{.name = "sr_plasma", .renderer = plasmasr, .huePause = 2000, .renderPause = 10, .soundReactive = true, .favorite = false},

        Pattern{.name = "solid", .renderer = solid, .huePause = 2000, .renderPause = 20, .soundReactive = false, .favorite = false},
        Pattern{.name = "test", .renderer = test, .huePause = 20, .renderPause = 20, .soundReactive = false, .favorite = false}
};

#define ARRAY_SIZE(A) (sizeof(A) / sizeof((A)[0]))

Pattern *findPattern(const char *name) {
    int i = 0;
    while (strcmp(patterns[i].name, name) && strcmp(patterns[i].name, "test")) {
        i++;
    }
    return &patterns[i];
}

Pattern *randomPattern(Strip *s) {
    Pattern *p;
    boolean nsrFavs = 0;

    int n = ARRAY_SIZE(patterns);
    for (int i = 0; i < n; i++) {
        if (!patterns[i].soundReactive && patterns[i].favorite) {
            nsrFavs++;
        }
    }

    RandomMode mode = s->randomMode;
//    if (mode == FAVORITES && favCount == 0) {
//        mode = buddySilent ? NOT_SOUND_REACTIVE : SOUND_REACTIVE;
//    } else if (buddySilent && mode == FAVORITES && nsrFavs == 0) {
//        mode = NOT_SOUND_REACTIVE;
//    } else if (buddySilent && mode == SOUND_REACTIVE) {
//        mode = NOT_SOUND_REACTIVE;
//    }

    do {
        int ri = random8(ARRAY_SIZE(patterns) - 1);
//        Serial.printf("ri: %d; mode: %d; silent: %d\n", ri, mode, buddySilent);
        p = &patterns[ri];
    } while ((mode == FAVORITES && (!p->favorite || (p->soundReactive && buddySilent))) ||
             (mode == SOUND_REACTIVE && !p->soundReactive) ||
             (mode == NOT_SOUND_REACTIVE && p->soundReactive));
    return p;
}

Pattern *nextPattern(Strip *s) {
    Pattern *p = s->pattern;
    int count = ARRAY_SIZE(patterns) - 1;  // skip test pattern
    for (int i = 0; i < count; i++) {
        if (p == &patterns[i] && i < count - 1) {
            return &patterns[i+1];
        }
    }
    return &patterns[0];
}

Pattern *prevPattern(Strip *s) {
    Pattern *p = s->pattern;
    int count = ARRAY_SIZE(patterns) - 1;  // skip test pattern
    for (int i = count - 1; i <= 0; i--) {
        if (p == &patterns[i] && i > 0) {
            return &patterns[i-1];
        }
    }
    return &patterns[count - 1];
}

char *favorites(char *favs) {
    char fav[32];
    favs[0] = '\0';
    strncat(favs, "\"favs\": {", 16);
    int i = 0;
    boolean first = true;
    while (strcmp(patterns[i].name, "test")) {
        if (patterns[i].favorite) {
            fav[0] = '\0';
            snprintf(fav, 24, "%s\"%s\":1", !first ? "," : "", patterns[i].name);
            strncat(favs, fav, 31);
            first = false;
        }
        i++;
    }
    strncat(favs, "},", 16);
    return favs;
}

void loadFavorites() {
    Serial.printf("Loading favorites...\n");
    char name[32];
    File f = SPIFFS.open(FAVS, "r");
    favCount = 0;
    if (f) {
        while (f.available()) {
            int l = f.readBytesUntil('\n', name, 31);
            name[l] = 0;
            Pattern *p = findPattern(name);
            if (p) {
                p->favorite = true;
                favCount++;
            }
        }
        f.close();
    }
}

void saveFavorites() {
    Serial.printf("Saving favorites...\n");
    File f = SPIFFS.open(FAVS, "w");
    favCount = 0;
    if (f) {
        int i = 0;
        while (strcmp(patterns[i].name, "test")) {
            if (patterns[i].favorite) {
                f.printf("%s\n", patterns[i].name);
                favCount++;
            }
            i++;
        }
        f.close();
    }
}
