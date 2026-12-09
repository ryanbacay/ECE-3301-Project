# Digital level and compass

STM32G431 firmware that reads orientation from a BNO055 sensor and displays
either a level or a compass on a 240 x 240 TFT. The level display rotates when
the device is inverted. The project is configured for STM32CubeIDE 1.19.0.

## Operation

- Press the user button to switch between level and compass views.
- Hold the user button for five seconds to start sensor calibration. Follow the
  instructions sent over the virtual COM port at 115200 baud, 8-N-1. The button
  press also switches the current view.
- When all calibration fields reach level 3, the profile is saved in the
  reserved flash page and restored on subsequent starts.

The serial port also reports orientation and calibration status periodically.
An independent watchdog resets the MCU if startup or the main loop stalls. Its
timeout is approximately four seconds at the nominal LSI clock frequency.
During calibration, each successful sensor status read refreshes the watchdog.
Import the project into STM32CubeIDE and build the Debug configuration to
program the NUCLEO-G431KB. The sensor and display must be connected according
to the pin assignments in the `.ioc` file.

## Components and references

MCU Devboard: https://www.st.com/en/evaluation-tools/nucleo-g431kb.html#documentation  
MCU: https://www.st.com/en/microcontrollers-microprocessors/stm32g431kb.html#overview  
MCU Reference Manual: https://www.st.com/resource/en/reference_manual/rm0440-stm32g4-series-advanced-armbased-32bit-mcus-stmicroelectronics.pdf  
MCU Programming Manual: https://www.st.com/resource/en/programming_manual/pm0214-stm32-cortexm4-mcus-and-mpus-programming-manual-stmicroelectronics.pdf

Display: https://www.digikey.com/en/products/detail/adafruit-industries-llc/4313/10313904 (need to run as 4-bit color)

Gyro Breakout: https://www.adafruit.com/product/2472  
Gyro Datasheet: https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf
