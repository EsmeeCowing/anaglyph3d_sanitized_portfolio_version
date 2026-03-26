/*
 * File: wasd_keyboard.c
 *
 * Description: implementation of keyboard module that only reads WASD and is built on a ps2 module that doesn't block execution of other code when reading scancodes.
 *
 * Author: Esmée Cowing <ecowing@stanford.edu>
 */
#include "wasd_keyboard.h"
#include "wasd_ps2.h"

/**********************************************************************
 *                         GLOBAL VARIABLES                          *
 **********************************************************************/

#define A_SCANCODE 0x1C
#define S_SCANCODE 0x1B
#define D_SCANCODE 0x23
#define W_SCANCODE 0x1D
#define RELEASE_SCANCODE 0xF0

/**********************************************************************
 *                    FILE-LEVEL GLOBAL VARIABLES                     *
 **********************************************************************/

static wasd_ps2_device_t *dev;
static int release_in_progress; //this just tells us whether or not to ignore the current scancode

/**********************************************************************
 *                        PUBLIC FUNCTIONS                            *
 **********************************************************************/

void wasd_keyboard_init(gpio_id_t clock_gpio, gpio_id_t data_gpio) {
    dev = wasdPS2New(clock_gpio, data_gpio);
    release_in_progress = 0;
}

int wasd_keyboard_read_next(char *return_val) {
    uint8_t scancode;

    read_next_scancode:

        if (!wasdPS2Read(dev, &scancode)){
            return 0;
        }

        // if the previous scancode was the release scancode, ignore this scancode
        if (release_in_progress){
            release_in_progress = 0;
            goto read_next_scancode;
        }

        //if this scancode starts release sequence, ignore the next scancode
        else if (scancode == RELEASE_SCANCODE){
            release_in_progress = 1;
            goto read_next_scancode;
        }

        //check for WASD keypresses
        else if (scancode == W_SCANCODE){
            *return_val = 'w';
            return 1;
        }
        else if (scancode == A_SCANCODE){
            *return_val = 'a';
            return 1;
        }
        else if (scancode == S_SCANCODE){
            *return_val = 's';
            return 1;
        }
        else if (scancode == D_SCANCODE){
            *return_val = 'd';
            return 1;
        }

    goto read_next_scancode;
}