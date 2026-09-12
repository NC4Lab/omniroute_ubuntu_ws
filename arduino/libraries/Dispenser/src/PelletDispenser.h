#ifndef PELLET_DISPENSER_H
#define PELLET_DISPENSER_H

#include <Arduino.h>
#include <Adafruit_MotorShield.h>

class PelletDispenser {
public:
  PelletDispenser(Stream &serial);

  bool begin();
  bool dispenseOne();
  bool dispense(unsigned long requestedPellets);
  bool beamIsClear();

private:
  static PelletDispenser *activeDispenser;
  static void sensorChanged();

  void handleSensorChanged();
  void resetCount();
  unsigned long readPelletCount();

  void finishDispense(const char *message);

  bool stopWasRequested();
  int takeCountedStep(
    uint8_t direction,
    unsigned long requestedPellets,
    unsigned long &displayedCount,
    int stepDelayMs,
    uint8_t stepStyle
  );
  int moveCountedSteps(
    unsigned long steps,
    uint8_t direction,
    unsigned long requestedPellets,
    unsigned long &displayedCount,
    int stepDelayMs,
    uint8_t stepStyle
  );
  int shakeHopper(
    int steps,
    int cycles,
    unsigned long requestedPellets,
    unsigned long &displayedCount,
    int stepDelayMs,
    uint8_t stepStyle
  );
  int mixSectionUntilPellet(
    unsigned long steps,
    uint8_t direction,
    unsigned long requestedPellets,
    unsigned long &displayedCount,
    unsigned long countBeforeMixing,
    unsigned long startedAtMs
  );
  int mixUntilPellet(unsigned long requestedPellets, unsigned long &displayedCount);

  Stream &_serial;
  Adafruit_MotorShield _motorShield;
  Adafruit_StepperMotor *_motor;

  volatile bool _countEnabled;
  volatile bool _beamWasBlocked;
  volatile unsigned long _pelletCount;
};

#endif

