#include "PelletDispenser.h"
#include <Wire.h>

namespace {
const int sensorPin = 2;
const int stepsPerRevolution = 200;
const int motorPort = 1;
const int holesInDisk = 8;
const int fullStepsPerHole = stepsPerRevolution / holesInDisk;

const int dispenseFullStepDelayMs = 40;
const int firstRecoveryFullSteps = fullStepsPerHole / 4;
const int firstRecoveryCycles = 2;
const int secondRecoveryFullSteps = fullStepsPerHole;
const int secondRecoveryCycles = 2;
const int thirdRecoveryFullSteps = fullStepsPerHole * 2;
const int thirdRecoveryCycles = 1;
const int recoveryStepDelayMs = 15;
const int aggressiveShakeFullSteps = fullStepsPerHole * 3;
const int aggressiveShakeCycles = 1;
const int aggressiveShakeStepDelayMs = 12;
const int extraMixFullSteps = fullStepsPerHole * 4;
const int extraMixCycles = 1;
const int extraMixStepDelayMs = 10;
const int lastResortFullSteps = fullStepsPerHole * 4;
const int lastResortStepDelayMs = 12;
const int maxGentleShakeAttempts = 3;

const unsigned long pelletTimeoutMs =
  fullStepsPerHole * dispenseFullStepDelayMs * 3UL;
const unsigned long recoveryWaitMs = 2000;
const unsigned long lastResortMixTimeoutMs = 5000;

const int MOTION_CONTINUE = 0;
const int MOTION_TARGET_REACHED = 1;
const int MOTION_STOPPED = 2;
const int MOTION_PELLET_DROPPED = 3;
const int MOTION_TIMEOUT = 4;
}

PelletDispenser *PelletDispenser::activeDispenser = NULL;

PelletDispenser::PelletDispenser(Stream &serial)
  : _serial(serial),
    _motorShield(),
    _motor(_motorShield.getStepper(stepsPerRevolution, motorPort)),
    _countEnabled(false),
    _beamWasBlocked(false),
    _pelletCount(0) {
}

bool PelletDispenser::begin() {
  activeDispenser = this;
  pinMode(sensorPin, INPUT);
  attachInterrupt(digitalPinToInterrupt(sensorPin), PelletDispenser::sensorChanged, CHANGE);

  if (!_motorShield.begin()) {
    _serial.println("Motor Shield not found. Check its power and seating.");
    return false;
  }

  return true;
}

bool PelletDispenser::dispenseOne() {
  return dispense(1);
}

bool PelletDispenser::beamIsClear() {
  return digitalRead(sensorPin) == LOW;
}

void PelletDispenser::sensorChanged() {
  if (activeDispenser != NULL) {
    activeDispenser->handleSensorChanged();
  }
}

void PelletDispenser::handleSensorChanged() {
  const int sensorState = digitalRead(sensorPin);

  if (sensorState == HIGH) {
    _beamWasBlocked = true;
    return;
  }

  if (_beamWasBlocked && _countEnabled) {
    _pelletCount++;
  }

  _beamWasBlocked = false;
}

void PelletDispenser::resetCount() {
  noInterrupts();
  _pelletCount = 0;
  _beamWasBlocked = (digitalRead(sensorPin) == HIGH);
  interrupts();
}

unsigned long PelletDispenser::readPelletCount() {
  noInterrupts();
  const unsigned long value = _pelletCount;
  interrupts();
  return value;
}

void PelletDispenser::finishDispense(const char *message) {
  noInterrupts();
  _countEnabled = false;
  interrupts();
  _motor->release();
  _serial.println(message);
}

bool PelletDispenser::stopWasRequested() {
  if (!_serial.available()) {
    return false;
  }

  const char command = _serial.read();
  return command == 's' || command == 'S';
}

int PelletDispenser::takeCountedStep(
  uint8_t direction,
  unsigned long requestedPellets,
  unsigned long &displayedCount,
  int stepDelayMs,
  uint8_t stepStyle
) {
  if (stopWasRequested()) {
    return MOTION_STOPPED;
  }

  _motor->onestep(direction, stepStyle);
  delay(stepDelayMs);

  const unsigned long currentCount = readPelletCount();
  if (currentCount != displayedCount) {
    displayedCount = currentCount;
    _serial.print("Pellet count: ");
    _serial.println(displayedCount);
  }

  return currentCount >= requestedPellets ? MOTION_TARGET_REACHED : MOTION_CONTINUE;
}

int PelletDispenser::moveCountedSteps(
  unsigned long steps,
  uint8_t direction,
  unsigned long requestedPellets,
  unsigned long &displayedCount,
  int stepDelayMs,
  uint8_t stepStyle
) {
  for (unsigned long step = 0; step < steps; step++) {
    const int result = takeCountedStep(
      direction, requestedPellets, displayedCount, stepDelayMs, stepStyle
    );
    if (result != MOTION_CONTINUE) {
      return result;
    }
  }

  return MOTION_CONTINUE;
}

int PelletDispenser::shakeHopper(
  int steps,
  int cycles,
  unsigned long requestedPellets,
  unsigned long &displayedCount,
  int stepDelayMs,
  uint8_t stepStyle
) {
  for (int cycle = 0; cycle < cycles; cycle++) {
    int result = moveCountedSteps(
      steps, BACKWARD, requestedPellets, displayedCount, stepDelayMs, stepStyle
    );
    if (result != MOTION_CONTINUE) return result;

    result = moveCountedSteps(
      steps * 2UL, FORWARD, requestedPellets, displayedCount, stepDelayMs, stepStyle
    );
    if (result != MOTION_CONTINUE) return result;

    result = moveCountedSteps(
      steps, BACKWARD, requestedPellets, displayedCount, stepDelayMs, stepStyle
    );
    if (result != MOTION_CONTINUE) return result;
  }

  return MOTION_CONTINUE;
}

int PelletDispenser::mixSectionUntilPellet(
  unsigned long steps,
  uint8_t direction,
  unsigned long requestedPellets,
  unsigned long &displayedCount,
  unsigned long countBeforeMixing,
  unsigned long startedAtMs
) {
  for (unsigned long step = 0; step < steps; step++) {
    if (millis() - startedAtMs >= lastResortMixTimeoutMs) {
      return MOTION_TIMEOUT;
    }

    const int result = takeCountedStep(
      direction, requestedPellets, displayedCount, lastResortStepDelayMs, DOUBLE
    );
    if (result != MOTION_CONTINUE) {
      return result;
    }

    if (readPelletCount() != countBeforeMixing) {
      return MOTION_PELLET_DROPPED;
    }
  }

  return MOTION_CONTINUE;
}

int PelletDispenser::mixUntilPellet(
  unsigned long requestedPellets,
  unsigned long &displayedCount
) {
  const unsigned long countBeforeMixing = readPelletCount();
  const unsigned long startedAtMs = millis();

  while (true) {
    int result = mixSectionUntilPellet(
      lastResortFullSteps, BACKWARD, requestedPellets, displayedCount,
      countBeforeMixing, startedAtMs
    );
    if (result != MOTION_CONTINUE) return result;

    result = mixSectionUntilPellet(
      lastResortFullSteps * 2UL, FORWARD, requestedPellets, displayedCount,
      countBeforeMixing, startedAtMs
    );
    if (result != MOTION_CONTINUE) return result;

    result = mixSectionUntilPellet(
      lastResortFullSteps, BACKWARD, requestedPellets, displayedCount,
      countBeforeMixing, startedAtMs
    );
    if (result != MOTION_CONTINUE) return result;
  }
}

bool PelletDispenser::dispense(unsigned long requestedPellets) {
  if (requestedPellets == 0) {
    return false;
  }

  if (!beamIsClear()) {
    _serial.println("Cannot start: sensor beam is blocked. Clear the sensor gap first.");
    return false;
  }

  resetCount();
  noInterrupts();
  _countEnabled = true;
  interrupts();

  unsigned long displayedCount = 0;
  unsigned long lastObservedCount = 0;
  unsigned long lastPelletAtMs = millis();
  unsigned long noPelletWaitMs = pelletTimeoutMs;
  int gentleShakeAttempts = 0;
  bool finalShakeUsed = false;
  bool extraMixUsed = false;

  while (true) {
    const int stepResult = takeCountedStep(
      FORWARD, requestedPellets, displayedCount, dispenseFullStepDelayMs, DOUBLE
    );

    if (stepResult == MOTION_TARGET_REACHED) {
      finishDispense("Target reached. Motor stopped.");
      return true;
    }
    if (stepResult == MOTION_STOPPED) {
      finishDispense("Stopped by user.");
      return false;
    }

    const unsigned long currentCount = readPelletCount();
    if (currentCount != lastObservedCount) {
      lastObservedCount = currentCount;
      lastPelletAtMs = millis();
      noPelletWaitMs = pelletTimeoutMs;
      gentleShakeAttempts = 0;
      finalShakeUsed = false;
      extraMixUsed = false;
      continue;
    }

    if (millis() - lastPelletAtMs < noPelletWaitMs) {
      continue;
    }

    if (gentleShakeAttempts < maxGentleShakeAttempts) {
      gentleShakeAttempts++;
      int recoveryFullSteps = firstRecoveryFullSteps;
      int recoveryCycles = firstRecoveryCycles;
      if (gentleShakeAttempts == 2) {
        recoveryFullSteps = secondRecoveryFullSteps;
        recoveryCycles = secondRecoveryCycles;
      } else if (gentleShakeAttempts == 3) {
        recoveryFullSteps = thirdRecoveryFullSteps;
        recoveryCycles = thirdRecoveryCycles;
      }

      const int shakeResult = shakeHopper(
        recoveryFullSteps, recoveryCycles, requestedPellets, displayedCount,
        recoveryStepDelayMs, DOUBLE
      );
      if (shakeResult == MOTION_TARGET_REACHED) {
        finishDispense("Target reached during recovery. Motor stopped.");
        return true;
      }
      if (shakeResult == MOTION_STOPPED) {
        finishDispense("Stopped by user.");
        return false;
      }

      lastPelletAtMs = millis();
      noPelletWaitMs = recoveryWaitMs;
      continue;
    }

    if (!finalShakeUsed) {
      finalShakeUsed = true;
      const int shakeResult = shakeHopper(
        aggressiveShakeFullSteps, aggressiveShakeCycles, requestedPellets, displayedCount,
        aggressiveShakeStepDelayMs, DOUBLE
      );
      if (shakeResult == MOTION_TARGET_REACHED) {
        finishDispense("Target reached during the final shake. Motor stopped.");
        return true;
      }
      if (shakeResult == MOTION_STOPPED) {
        finishDispense("Stopped by user.");
        return false;
      }

      const unsigned long countAfterFinalShake = readPelletCount();
      if (countAfterFinalShake != lastObservedCount) {
        lastObservedCount = countAfterFinalShake;
        lastPelletAtMs = millis();
        noPelletWaitMs = pelletTimeoutMs;
        gentleShakeAttempts = 0;
        finalShakeUsed = false;
        extraMixUsed = false;
        continue;
      }

      lastPelletAtMs = millis();
      noPelletWaitMs = recoveryWaitMs;
      continue;
    }

    if (!extraMixUsed) {
      extraMixUsed = true;
      const int shakeResult = shakeHopper(
        extraMixFullSteps, extraMixCycles, requestedPellets, displayedCount,
        extraMixStepDelayMs, DOUBLE
      );
      if (shakeResult == MOTION_TARGET_REACHED) {
        finishDispense("Target reached during extra mixing. Motor stopped.");
        return true;
      }
      if (shakeResult == MOTION_STOPPED) {
        finishDispense("Stopped by user.");
        return false;
      }

      const unsigned long countAfterExtraMix = readPelletCount();
      if (countAfterExtraMix != lastObservedCount) {
        lastObservedCount = countAfterExtraMix;
        lastPelletAtMs = millis();
        noPelletWaitMs = pelletTimeoutMs;
        gentleShakeAttempts = 0;
        finalShakeUsed = false;
        extraMixUsed = false;
        continue;
      }

      lastPelletAtMs = millis();
      noPelletWaitMs = recoveryWaitMs;
      continue;
    }

    const int mixResult = mixUntilPellet(requestedPellets, displayedCount);
    if (mixResult == MOTION_TARGET_REACHED) {
      finishDispense("Target reached during wide mixing. Motor stopped.");
      return true;
    }
    if (mixResult == MOTION_STOPPED) {
      finishDispense("Stopped by user.");
      return false;
    }
    if (mixResult == MOTION_TIMEOUT) {
      finishDispense("Wide mixing did not drop a pellet in 5 seconds.");
      return false;
    }

    lastObservedCount = readPelletCount();
    lastPelletAtMs = millis();
    noPelletWaitMs = pelletTimeoutMs;
    gentleShakeAttempts = 0;
    finalShakeUsed = false;
    extraMixUsed = false;
  }
}

