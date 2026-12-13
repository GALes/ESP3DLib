/*
  serial2socket.h -  serial 2 socket functions class

  Copyright (c) 2014 Luc Lebosse. All rights reserved.

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
  Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/


#ifndef _SERIAL_2_SOCKET_H_
#define _SERIAL_2_SOCKET_H_

#include <Print.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#define S2S_TXBUFFERSIZE 1200
#define S2S_RXBUFFERSIZE 128
#define S2S_FLUSHTIMEOUT 500
class Serial_2_Socket: public Stream
{
public:
    Serial_2_Socket();
    ~Serial_2_Socket();
    size_t write(uint8_t c);
    size_t write(const uint8_t *buffer, size_t size);

    inline size_t write(const char * s)
    {
        return write((uint8_t*) s, strlen(s));
    }
    inline size_t write(unsigned long n)
    {
        return write((uint8_t) n);
    }
    inline size_t write(long n)
    {
        return write((uint8_t) n);
    }
    inline size_t write(unsigned int n)
    {
        return write((uint8_t) n);
    }
    inline size_t write(int n)
    {
        return write((uint8_t) n);
    }
    long baudRate();
    void begin(long speed);
    void end();
    void enable(bool enable=true);
    bool started();
    int available();
    int peek(void);
    int read(void);
    bool push (const uint8_t *buffer, size_t size);
    void flush(void);
    void handle_flush();
    void handle();
    operator bool() const;
    void pause(bool state=true);
    bool isPaused();
private:
    void dispatch_tx();
    volatile bool _started;
    volatile bool _paused;
    // TX: written by the host (Marlin's loop task), sent by the ESP3DLib task.
    // write() only copies into _TXbuffer under _TXmutex. handle() moves the
    // complete lines to _TXsendbuffer and dispatches them from the ESP3DLib task,
    // so the host never waits on a network client.
    StaticSemaphore_t _TXmutexBuffer;
    SemaphoreHandle_t _TXmutex;
    volatile uint32_t _lastflush;
    volatile bool _flushrequested;
    uint8_t _TXbuffer[S2S_TXBUFFERSIZE];
    volatile uint16_t _TXbufferSize;
    uint8_t _TXsendbuffer[S2S_TXBUFFERSIZE + 1];
    // RX: single-consumer ring. push() (ESP3DLib side) only moves _RXhead,
    // read() (host side) only moves _RXtail. Producers are serialized by _RXmutex.
    StaticSemaphore_t _RXmutexBuffer;
    SemaphoreHandle_t _RXmutex;
    uint8_t _RXbuffer[S2S_RXBUFFERSIZE + 1];   // One slot stays empty to tell full from empty
    volatile uint16_t _RXhead;
    volatile uint16_t _RXtail;
};


extern Serial_2_Socket Serial2Socket;

#endif
