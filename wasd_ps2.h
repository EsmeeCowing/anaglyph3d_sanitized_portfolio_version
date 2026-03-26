#ifndef WASD_PS2_H
#define WASD_PS2_H 
/*
 * File: wasd_ps2.h
 *
 * Description: header for a ps2 module that doesn't block execution of other code while waiting for a key to be pressed.
 *
 * Author: Esmée Cowing <ecowing@stanford.edu>
 */
#include <stdint.h>
#include "gpio.h"

//ps2 device for wasd keyboard
typedef struct wasd_ps2_device wasd_ps2_device_t;

//Purpose: initialize a PS/2 keyboard device by configuring the clock and data GPIO pins, setting up the scancode ring buffer, and enabling gpio interrupts.
//Arguments: 
//  clock_gpio: GPIO pin connected to the PS/2 clock line.
//  data_gpio: GPIO pin connected to the PS/2 data line.
//Returns: pointer to PS/2 device instance.
wasd_ps2_device_t *wasdPS2New(gpio_id_t clock_gpio, gpio_id_t data_gpio);

//Purpose: Read the next available PS/2 scancode from the device buffer (or do nothing if there is none)
//Arguments: 
//  dev: pointer to a previously initialized PS/2 device instance returned by wasdPS2New.
//  return_val: pointer to a uint8_t where the scancode will be stored.
//Returns: 1 if a scancode was read successfully, and 0 if no scancode is currently available.
int wasdPS2Read(wasd_ps2_device_t *dev, uint8_t *return_val);

#endif