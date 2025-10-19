/*
 * HAL_UART_Stream.h
 *
 *  Created on: Oct 9, 2025
 *      Author: ehrfds
 */

// Core/Libs/HAL_UART_Stream.h

#ifndef HAL_UART_STREAM_H_
#define HAL_UART_STREAM_H_

#include "stm32f1xx_hal.h"
#include <stdint.h> // For uint8_t

// A minimal Stream class definition to satisfy the Adafruit library
class Stream {
public:
    virtual ~Stream() {}
    virtual int available() = 0;
    virtual int read() = 0;
    virtual size_t write(uint8_t) = 0;
};


// Our wrapper class that uses STM32 HAL functions
class HAL_UART_Stream : public Stream {
public:
    // Constructor
    HAL_UART_Stream(UART_HandleTypeDef* huart);

    // Virtual functions from Stream that we must implement
    int available() override;
    int read() override;
    size_t write(uint8_t data) override;

private:
    UART_HandleTypeDef* _huart;
};

#endif /* HAL_UART_STREAM_H_ */
