#ifndef WASD_KEYBOARD_H
#define WASD_KEYBOARD_H
/*
 * File: wasd_keyboard.h
 *
 * Description: Header for quick keyboard module that only reads WASD and is built on a ps2 module that doesn't block execution of other code when reading scancodes.
 *
 * Author: Esmée Cowing <ecowing@stanford.edu>
 */
#include "gpio.h"

//Purpose: Initialize the WASD keyboardvby creating and configuring PS/2 device used to receive keyboard scancodes.
//Arguments: 
//  clock_gpio: GPIO pin connected to the PS/2 clock line.
//  data_gpio: GPIO pin connected to the PS/2 data line.
void wasd_keyboard_init(gpio_id_t clock_gpio, gpio_id_t data_gpio);

//Purpose: Read the next available WASD key press from the ps2 input stream. Every non-wasd press is ignored.
//Arguments: 
//  return_val: Pointer to a char where the key value will be stored. The stored value will be 'w', 'a', 's', or 'd'.
//Returns: 1 if a WASD key press was read successfully, and 0 if no complete key press currently available to read
int wasd_keyboard_read_next(char* return_val);

#endif