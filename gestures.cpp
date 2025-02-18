#include <Wire.h>
#include <SparkFun_APDS9960.h>

SparkFun_APDS9960 apds;
uint8_t gestureError = 3;

void setupGestures() {
    apds = SparkFun_APDS9960();
    if (apds.init()) {
        Serial.println(F("APDS-9960 initialization complete"));
        gestureError = 0;
    } else {
        Serial.println(F("Something went wrong during APDS-9960 init!"));
        gestureError = 1;
    }

    // Start running the APDS-9960 gesture sensor engine
    if (apds.enableGestureSensor(false)) {
        Serial.println(F("Gesture sensor is now running"));
        gestureError = 0;
    } else {
        Serial.println(F("Something went wrong during gesture sensor init!"));
        gestureError = 2;
    }
}

extern void onOff(boolean on);
extern void selectEffect();
extern void skipEffectAll();
extern void skipEffectFavorites();

void handleGesture() {
    if (apds.isGestureAvailable()) {
        switch (apds.readGesture()) {
            case DIR_UP:
                onOff(true);
                break;
            case DIR_DOWN:
                onOff(false);
                break;
            case DIR_RIGHT:
                skipEffectAll();
                break;
            case DIR_LEFT:
                skipEffectFavorites();
                break;
            case DIR_FAR:
                selectEffect();
                break;
            case DIR_NEAR:
                selectEffect();
                break;
            default:
                selectEffect();
                break;
        }
    }
}
