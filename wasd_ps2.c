/*
 * File: wasd_ps2.c
 *
 * Description: implementation of a ps2 module that doesn't block execution of other code while waiting for a key to be pressed.
 *
 * Author: Esmée Cowing <ecowing@stanford.edu>
 */

#include "gpio.h"
#include "gpio_interrupt.h"
#include "gpio_extra.h"
#include "malloc.h"
#include "ringbuffer.h"
#include "timer.h"
#include "wasd_ps2.h"

/**********************************************************************
 *                         GLOBAL VARIABLES                          *
 **********************************************************************/

#define MAX_EDGE_INTERVAL_USEC 500

/**********************************************************************
 *                    FILE-LEVEL GLOBAL VARIABLES                     *
 **********************************************************************/

struct wasd_ps2_device {
    gpio_id_t clock;
    gpio_id_t data;
    rb_t* rb;
    uint8_t final_value;
    uint8_t num_ones;
    uint8_t bit_index;
    unsigned long edge_timestamp;
    unsigned long new_edge_timestamp;
};

/**********************************************************************
 *                         HELPER FUNCTIONS                           *
 **********************************************************************/

static unsigned long getTimestampUsec() {
    return timer_get_ticks() / TICKS_PER_USEC;
}

static void zeroDevScancode(wasd_ps2_device_t* dev){
    dev->final_value = 0;
    dev->num_ones = 0;
    dev->bit_index = 0;
}

/**********************************************************************
 *                       PUBLIC FUNCTIONS                             *
 **********************************************************************/

void wasdPS2HandleReadBit(void* aux_data){
    wasd_ps2_device_t* dev = (wasd_ps2_device_t*) aux_data;

    dev->new_edge_timestamp = getTimestampUsec();
    uint8_t cur_bit = gpio_read(dev->data);

    if (dev->bit_index == 0){
        //check start bit
        if (cur_bit == 0){
            dev->bit_index++;
            dev->final_value = 0;
            dev->num_ones = 0;
            dev->edge_timestamp = dev->new_edge_timestamp;
        }
    }
    else{
        //timing check
        if (dev->new_edge_timestamp - dev->edge_timestamp > MAX_EDGE_INTERVAL_USEC){
            zeroDevScancode(dev);
            gpio_interrupt_clear(dev->clock);
            return;
        }
        //read data bit
        else if ((dev->bit_index >= 1) && (dev->bit_index <= 8)){
            dev->final_value |= cur_bit << (dev->bit_index-1);
            dev->num_ones += cur_bit;
            dev->bit_index++;
        }
        //read parity bit
        else if (dev->bit_index == 9){
            if ((((dev->num_ones + cur_bit) % 2) == 0)){
                zeroDevScancode(dev);
                gpio_interrupt_clear(dev->clock);
                return;
            }
            dev->bit_index++;
        }
        //read stop bit
        else if (dev->bit_index == 10){
            if (cur_bit == 1){
                if (!rb_full(dev->rb)){
                    rb_enqueue(dev->rb, dev->final_value);
                }
            }
            zeroDevScancode(dev);
        }
        else{
            zeroDevScancode(dev);
        }
    }

    dev->edge_timestamp = dev->new_edge_timestamp;
    gpio_interrupt_clear(dev->clock);
}


wasd_ps2_device_t *wasdPS2New(gpio_id_t clock_gpio, gpio_id_t data_gpio) {
    wasd_ps2_device_t *dev = malloc(sizeof(*dev));

    dev->clock = clock_gpio;
    gpio_set_input(dev->clock);
    gpio_set_pullup(dev->clock);

    dev->data = data_gpio;
    gpio_set_input(dev->data);
    gpio_set_pullup(dev->data);

    dev->rb = rb_new();
    zeroDevScancode(dev);

    dev->edge_timestamp = getTimestampUsec();
    dev->new_edge_timestamp = dev->edge_timestamp;

    gpio_interrupt_init();
    gpio_interrupt_config(dev->clock, GPIO_INTERRUPT_NEGATIVE_EDGE, false);
    gpio_interrupt_register_handler(dev->clock, wasdPS2HandleReadBit, dev);
    gpio_interrupt_enable(dev->clock);

    return dev;
}

// Read a single PS2 scancode. Returns 1 if a scancode is available, and 0 otherwise.
int wasdPS2Read(wasd_ps2_device_t *dev, uint8_t *return_val){
    if (rb_empty(dev->rb)){
        return 0;
    }
    *return_val = rb_dequeue(dev->rb);
    return 1;
}