//
// FILE            fakeDevice.c
//
// Copyright 2026 Seamware
// SPDX-License-Identifier: Apache-2.0
//
#include <errno.h>                                    // errno, EAGAIN, ECONNREFUSED, EPIPE
#include <pthread.h>                                  // pthread_mutex_*
#include <stdio.h>                                    // snprintf, fopen
#include <stdlib.h>                                   // mkstemp
#include <string.h>                                   // memcpy
#include <time.h>                                     // nanosleep
#include <unistd.h>                                   // close, unlink

#include "mocks.h"                                    // *Mock
#include "fakeDevice.h"                               // Own interface

extern void bridgeRegister(BridgeDriver* driverP);

uint16_t      deviceHolding[65536];
uint16_t      deviceInput[65536];
bool          deviceCoil[65536];
bool          deviceDiscrete[65536];
int           deviceException = 2;
BridgeDriver  driver;

static pthread_mutex_t  mutex = PTHREAD_MUTEX_INITIALIZER;
static DeviceMode       mode  = DeviceOk;
static int              connects = 0;
static int              requests = 0;
static int              writes   = 0;
static char             writesText[16 * 1024];
static uint8_t          answer[300];                  // what is there to be received
static int              answerLen = 0;
static int              answerIx  = 0;
static int              onThisOne = 0;                // requests on this connection



static int fakeConnect(int fd, const struct sockaddr* addrP, socklen_t len)
{
  (void) fd;
  (void) addrP;
  (void) len;

  pthread_mutex_lock(&mutex);
  bool there = (mode != DeviceNotThere);
  if (there == true)
    connects++;
  onThisOne = 0;
  answerLen = 0;
  answerIx  = 0;
  pthread_mutex_unlock(&mutex);

  if (there == false)
    errno = ECONNREFUSED;
  return (there == true) ? 0 : -1;
}



//
// pduAnswer - a request's PDU into the response's; its length
//
static int pduAnswer(const uint8_t* pdu, int pduLen, uint8_t* out)
{
  int address = (pdu[1] << 8) | pdu[2];
  int count   = (pdu[3] << 8) | pdu[4];

  out[0] = pdu[0];

  if ((pdu[0] == 1) || (pdu[0] == 2))
  {
    out[1] = 1;
    out[2] = ((pdu[0] == 1) ? deviceCoil : deviceDiscrete)[address] ? 0xFF : 0xFE;    // the bits after the one asked for are not it
    return 3;
  }

  if ((pdu[0] == 3) || (pdu[0] == 4))
  {
    const uint16_t* regs = (pdu[0] == 3) ? deviceHolding : deviceInput;

    out[1] = count * 2;
    for (int ix = 0; ix < count; ix++)
    {
      out[2 + ix * 2] = regs[address + ix] >> 8;
      out[3 + ix * 2] = regs[address + ix] & 0xFF;
    }
    return 2 + count * 2;
  }

  memcpy(out, pdu, 5);                                // the writes: 5, 6 and 16 answer with their first five bytes
  return 5;
}



static ssize_t fakeSend(int fd, const void* buf, size_t n, int flags)
{
  const uint8_t* frame = (const uint8_t*) buf;

  (void) fd;
  (void) flags;

  pthread_mutex_lock(&mutex);
  requests++;

  if ((mode == DeviceClosesLate) && (++onThisOne > 1))
  {
    answerLen = 0;
    answerIx  = 0;
    pthread_mutex_unlock(&mutex);
    return n;
  }

  if (mode == DeviceSendFails)
  {
    pthread_mutex_unlock(&mutex);
    errno = EPIPE;
    return -1;
  }

  COR_CHECK_INT(frame[2] | frame[3], 0);              // the protocol: Modbus
  COR_CHECK_INT((frame[4] << 8) | frame[5], n - 6);   // the length: the unit and the PDU

  if ((frame[7] == 5) || (frame[7] == 6) || (frame[7] == 16))
  {
    char* tP  = &writesText[strlen(writesText)];

    tP += sprintf(tP, "%d:", frame[6]);
    for (unsigned int ix = 7; ix < n; ix++)
      tP += sprintf(tP, " %02x", frame[ix]);
    sprintf(tP, "\n");
    writes++;
  }

  uint8_t* pdu = &answer[7];
  int      len = pduAnswer(&frame[7], n - 7, pdu);

  switch (mode)
  {
  case DeviceSilent:               len = -7;                                                  break;
  case DeviceWrongFunction:        pdu[0] = 0x2B;                                             break;
  case DeviceWrongByteCount:       pdu[1] = 0;                                                break;
  case DeviceEmpty:                len = 1;                                                   break;
  case DeviceException:            pdu[0] |= 0x80; pdu[1] = deviceException; len = 2;         break;
  case DeviceExceptionWithoutCode: pdu[0] |= 0x80; pdu[1] = 2; len = 1;                       break;
  default:                                                                                    break;
  }

  memcpy(answer, frame, 7);
  answer[4] = 0;
  answer[5] = len + 1;
  answerLen = 7 + len;
  answerIx  = 0;

  if      (mode == DeviceWrongTransaction)  answer[1] ^= 1;
  else if (mode == DeviceWrongProtocol)     answer[3]  = 1;
  else if (mode == DeviceTooShort)          answer[5]  = 1;
  else if (mode == DeviceTooLong)           answer[5]  = 255;
  else if (mode == DeviceHeaderOnly)        answerLen  = 7;
  else if (mode == DeviceBabbles)           answer[answerLen++] = 0;

  pthread_mutex_unlock(&mutex);
  return n;
}



static ssize_t fakeRecv(int fd, void* buf, size_t n, int flags)
{
  (void) fd;

  pthread_mutex_lock(&mutex);

  ssize_t r = answerLen - answerIx;
  if (r > (ssize_t) n)
    r = n;
  if ((mode == DeviceBytewise) && (r > 1))
    r = 1;

  if (r > 0)
  {
    memcpy(buf, &answer[answerIx], r);
    if ((flags & MSG_PEEK) == 0)
      answerIx += r;
  }
  else if ((mode != DeviceClosesIdle) && ((mode != DeviceClosesLate) || (onThisOne < 2)))    // those: 0, the end
  {
    errno = EAGAIN;
    r     = -1;
  }

  pthread_mutex_unlock(&mutex);
  return r;
}



void deviceStart(void)
{
  connectMock = fakeConnect;
  sendMock    = fakeSend;
  recvMock    = fakeRecv;
}



void deviceSet(DeviceMode _mode)
{
  pthread_mutex_lock(&mutex);
  mode = _mode;
  pthread_mutex_unlock(&mutex);
}



static int counterGet(const int* counterP)
{
  pthread_mutex_lock(&mutex);
  int n = *counterP;
  pthread_mutex_unlock(&mutex);
  return n;
}

int deviceConnects(void) { return counterGet(&connects); }
int deviceRequests(void) { return counterGet(&requests); }



static bool counterAwait(const int* counterP, int n)
{
  struct timespec ms = { 0, 1000000 };

  for (int ix = 0; ix < 2000; ix++)
  {
    if (counterGet(counterP) >= n)
      return true;
    nanosleep(&ms, NULL);
  }

  return false;
}

bool deviceAwaitWrites(int n)      { return counterAwait(&writes, n);                          }
bool deviceAwaitRequests(int more) { return counterAwait(&requests, deviceRequests() + more);  }



const char* deviceWrites(void)
{
  static char copy[sizeof(writesText)];

  pthread_mutex_lock(&mutex);
  strcpy(copy, writesText);
  pthread_mutex_unlock(&mutex);
  return copy;
}



int driverStart(const char* config)
{
  char file[] = "/tmp/modbusTestXXXXXX";

  driver            = (BridgeDriver) { 0 };
  driver.abiVersion = BRIDGE_ABI_VERSION;
  bridgeRegister(&driver);

  if (config == NULL)
    return driver.init(NULL, &testBroker);

  close(mkstemp(file));

  FILE* fP = fopen(file, "w");
  fprintf(fP, "%s", config);
  fclose(fP);

  int r = driver.init(file, &testBroker);
  unlink(file);
  return r;
}
