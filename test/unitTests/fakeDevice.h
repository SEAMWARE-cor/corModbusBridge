#ifndef TEST_FAKEDEVICE_H_
#define TEST_FAKEDEVICE_H_

//
// FILE            fakeDevice.h
//
// Copyright 2026 Seamware
// SPDX-License-Identifier: Apache-2.0
//
// A Modbus TCP device without a network: connect, send and recv are mocks, and what is sent is answered at once - as the
// Modbus Application Protocol (V1.1b3) and the Messaging on TCP/IP guide (V1.0b) say, or in one of the wrong ways below
//
#include <stdbool.h>                                  // bool
#include <stdint.h>                                   // uint16_t

#include "corBase/corUnitTest.h"                      // COR_TEST, COR_CHECK*
#include "corBridge/BridgeDriver.h"                   // BridgeDriver
#include "corBridge/bridgeTestBroker.h"               // testBroker, testBrokerSaid, testBrokerAwait



typedef enum DeviceMode
{
  DeviceOk,
  DeviceBytewise,                                     // the answer, one byte in each recv
  DeviceSilent,                                       // no answer
  DeviceHeaderOnly,                                   // the 7 bytes of the header, no more
  DeviceNotThere,                                     // connect fails
  DeviceSendFails,
  DeviceClosesIdle,                                   // answers, and closes the connection after
  DeviceClosesLate,                                   // ... which is seen only when the next request has been sent
  DeviceBabbles,                                      // answers, and says something more that nobody asked for
  DeviceWrongTransaction,
  DeviceWrongProtocol,
  DeviceTooShort,                                     // a length field of 1: no PDU
  DeviceTooLong,                                      // a length field of 255: more than a PDU can be
  DeviceWrongFunction,
  DeviceWrongByteCount,
  DeviceEmpty,                                        // the function code, and nothing
  DeviceException,                                    // deviceException is the code
  DeviceExceptionWithoutCode
} DeviceMode;

extern uint16_t     deviceHolding[65536];
extern uint16_t     deviceInput[65536];
extern bool         deviceCoil[65536];
extern bool         deviceDiscrete[65536];
extern int          deviceException;

extern void         deviceStart(void);                // the mocks set: from here on there is a device
extern void         deviceSet(DeviceMode mode);
extern int          deviceConnects(void);             // connections so far
extern int          deviceRequests(void);             // requests so far
extern const char*  deviceWrites(void);               // the write requests so far, a line each: "<unit>: <the PDU, hex>"
extern bool         deviceAwaitWrites(int n);         // until there are n; false: not in 2 s
extern bool         deviceAwaitRequests(int more);    // until there have been that many more; false: not in 2 s

extern BridgeDriver driver;                           // the plugin's, once driverStart is called
extern int          driverStart(const char* config);  // bridgeRegister, and init with a file that holds config (NULL: no file)

#endif  // TEST_FAKEDEVICE_H_
