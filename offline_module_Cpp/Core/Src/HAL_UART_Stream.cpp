/*
 * HAL_UART_Stream.cpp
 *
 *  Created on: Oct 9, 2025
 *      Author: ehrfds
 */


// Core/Libs/HAL_UART_Stream.cpp

#include "HAL_UART_Stream.h"

HAL_UART_Stream::HAL_UART_Stream(UART_HandleTypeDef* huart) : _huart(huart) {}

/**
 * @brief Checks if data is available to be read.
 * @note This is a simplified implementation. It always returns 1,
 * and the read() function will handle a short timeout.
 * A more complex version would use interrupts and a circular buffer.
 */
int HAL_UART_Stream::available() {
    return 1; // Simplification: always assume data could be available.
}

/**
 * @brief Reads a single byte from the UART port.
 * @return The byte read, or -1 if a timeout occurs.
 */
int HAL_UART_Stream::read() {
    uint8_t data;
    // Wait for a byte with a short timeout (e.g., 100ms)
    if (HAL_UART_Receive(_huart, &data, 1, 100) == HAL_OK) {
        return data;
    }
    return -1; // Return -1 on timeout or error
}

/**
 * @brief Writes a single byte to the UART port.
 * @param data The byte to write.
 * @return 1 on success.
 */
size_t HAL_UART_Stream::write(uint8_t data) {
    // Transmit a single byte with a short timeout
    if (HAL_UART_Transmit(_huart, &data, 1, 100) == HAL_OK) {
        return 1; // Required to return number of bytes written
    }
    return 0;
}

