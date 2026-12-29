//
// FILE            modbusRegister.c
//
// AUTHOR          Ken Zangelin
//
// Copyright 2026 Seamware
// SPDX-License-Identifier: Apache-2.0
//
// The Modbus TCP bridge - see doc/modbus-bridge.md.
//
// One Bridge is one Modbus server (host:port); one Channel is one value in it. The endpoint is the
// ADDRESS - [unit/<n>/]coil|discrete|holding|input/<address> - and how to read it (type, word order,
// scale, poll, deadband) is the Channel's channelInfo, key-value pairs as NGSI-LD's receiverInfo
// (channelAddInfo, bridge ABI 9):
//
//   "holding/40001": { ..., "channelInfo": [ {"key": "type", "value": "float32"}, {"key": "order", "value": "CDAB"} ] }
//
// Modbus pushes nothing, so the plugin polls - one thread per Bridge, one request at a time - and
// reports a value only when it changed (beyond its deadband): a register read every second for an
// hour would otherwise be 3600 attribute writes, notifications and TRoE rows for one value.
//
// A write (publish) is queued and sent by the same thread: publish() runs on a broker thread inside
// the request that changed the attribute, and a Modbus round trip through a serial gateway can be
// 100 ms. Whether the device accepted it is logged - the seam has no way back for it yet
// (doc/modbus-bridge.md § 3.4).
//
// The configuration (the Bridge's member of the --bridgeConfig file):
//
//   "modbus": { "server": { "host": "10.0.0.5", "port": 502, "unit": 1, "pollMs": 1000, "timeoutMs": 500 },
//               "ngsild": { "topics": { "<address>": { "entityId": ..., "entityType": ..., "attribute": ..., "channelInfo": [...] } } } }
//
#include <pthread.h>                                  // pthread_*
#include <stdio.h>                                    // snprintf, fopen, fread
#include <stdlib.h>                                   // malloc, free, strtol, strtod
#include <string.h>                                   // strcmp, strdup, strncmp, strchr, memset, memcpy
#include <strings.h>                                  // strcasecmp
#include <limits.h>                                   // INT_MAX
#include <stdint.h>                                   // uint8_t, uint16_t, uint32_t, uint64_t, int64_t
#include <stdbool.h>                                  // bool
#include <math.h>                                     // fabs, isfinite, round
#include <errno.h>                                    // errno, EAGAIN
#include <time.h>                                     // clock_gettime, nanosleep
#include <unistd.h>                                   // close
#include <netdb.h>                                    // getaddrinfo
#include <sys/socket.h>                               // socket, connect, send, recv, setsockopt
#include <sys/time.h>                                 // struct timeval
#include <netinet/in.h>                               // IPPROTO_TCP
#include <netinet/tcp.h>                              // TCP_NODELAY

#include "corLog/corLog.h"                            // COR_E, COR_W, COR_V
#include "corAlloc/CorAlloc.h"                        // CorAlloc
#include "corAlloc/corAllocBufferInit.h"              // corAllocBufferInit
#include "corAlloc/corAllocBufferReset.h"             // corAllocBufferReset
#include "corJson/CorJson.h"                          // CorJson
#include "corJson/corJsonCreate.h"                    // corJsonCreate
#include "corJson/corJsonParse.h"                     // corJsonParse
#include "corTree/CorNode.h"                          // CorNode
#include "corTree/corTreeLookup.h"                    // corTreeLookup

#include "corBridge/BridgeDriver.h"                   // BridgeDriver, BridgeRegisterFunc
#include "corBridge/BridgeBroker.h"                   // BridgeBroker, BRIDGE_*



// -----------------------------------------------------------------------------
//
// ModbusTable - the four tables a device exposes
//
typedef enum ModbusTable
{
  MbCoil,                                             // 1 bit, read/write    fc 1, 5
  MbDiscrete,                                         // 1 bit, read only     fc 2
  MbHolding,                                          // 16 bit, read/write   fc 3, 6, 16
  MbInput                                             // 16 bit, read only    fc 4
} ModbusTable;



// -----------------------------------------------------------------------------
//
// ModbusType - how the registers of one value are read
//
typedef enum ModbusType
{
  MbBool,
  MbInt16,
  MbUint16,
  MbInt32,
  MbUint32,
  MbFloat32,
  MbFloat64
} ModbusType;



// -----------------------------------------------------------------------------
//
// ModbusPoint - one Channel: where the value is, how to read it, and what was last reported
//
typedef struct ModbusPoint
{
  char*        endpoint;                              // as the broker names the Channel
  ModbusTable  table;
  int          address;                               // 0-based
  ModbusType   type;
  int          regs;                                  // registers (or bits: 1) the value takes
  char         order[5];                              // ABCD, CDAB, BADC, DCBA
  double       scale;
  double       offset;
  int          unit;
  int          pollMs;                                // 0: not polled (an outbound-only Channel)
  double       deadband;
  int64_t      dueMs;                                 // next poll, monotonic ms
  bool         reported;                              // a value has been reported
  double       last;                                  // ... and this was it
  char         lastJson[64];
  const char*  status;                                // "ok", "timeout", "illegalAddress", ... - last one reported
  uint64_t     generation;                            // unique per channelAdd: "is it still the same Channel?"
  bool         inUse;
} ModbusPoint;



// -----------------------------------------------------------------------------
//
// ModbusWrite - a queued write: the PDU is built at publish() time, sent by the I/O thread
//
typedef struct ModbusWrite
{
  char*                endpoint;
  int                  unit;
  uint8_t              pdu[260];
  int                  pduLen;
  struct ModbusWrite*  next;
} ModbusWrite;



// -----------------------------------------------------------------------------
//
// Module state
//
#define MODBUS_POINTS_MAX     512
#define MODBUS_ENDPOINT_SIZE  512                     // of an endpoint, with its NUL



// -----------------------------------------------------------------------------
//
// ModbusServer - where a Bridge's device is, and the defaults of its Channels
//
typedef struct ModbusServer
{
  char  host[256];
  int   port;
  int   unit;                                         // a Channel's unit when its address names none
  int   pollMs;                                       // a Channel's poll when its channelInfo names none
  int   timeoutMs;
} ModbusServer;



// -----------------------------------------------------------------------------
//
// ModbusConn - one Bridge: one Modbus server, its Channels, its write queue and its I/O thread
//
// The plugin's own Bridge (alias modbus, the configuration file's) is fileConn; each Bridge made over the broker's
// API (bridgeAdd, bridge ABI 17) one of its own, calloc'ed, its alias what the broker gave it.
//
typedef struct ModbusConn
{
  char*            alias;                             // what sampleIn is told, and the log lines' name
  ModbusServer     server;
  ModbusPoint      points[MODBUS_POINTS_MAX];
  pthread_mutex_t  mtx;
  ModbusWrite*     writeHead;
  ModbusWrite*     writeTail;
  pthread_t        ioThread;
  pthread_mutex_t  startMtx;                          // held while the Bridge changes: a new ioThread waits for it
  volatile bool    running;
  int              sock;
  uint16_t         transaction;
  uint64_t         generations;
} ModbusConn;

static const BridgeBroker*  brokerP  = NULL;
static ModbusConn           fileConn = { .alias = "modbus", .server = { "127.0.0.1", 502, 1, 1000, 500 }, .mtx = PTHREAD_MUTEX_INITIALIZER, .startMtx = PTHREAD_MUTEX_INITIALIZER, .sock = -1 };



// -----------------------------------------------------------------------------
//
// nowMs - monotonic milliseconds
//
static int64_t nowMs(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (int64_t) ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}



// -----------------------------------------------------------------------------
//
// nowNs - wall-clock nanoseconds, the time a value was read (Modbus has no timestamps)
//
static int64_t nowNs(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return (int64_t) ts.tv_sec * 1000000000LL + ts.tv_nsec;
}



// -----------------------------------------------------------------------------
//
// typeFromName -
//
static bool typeFromName(const char* name, int nameLen, ModbusType* typeP, int* regsP)
{
  static const struct { const char* name; ModbusType type; int regs; } types[] =
  {
    { "bool",    MbBool,    1 },
    { "int16",   MbInt16,   1 },
    { "uint16",  MbUint16,  1 },
    { "int32",   MbInt32,   2 },
    { "uint32",  MbUint32,  2 },
    { "float32", MbFloat32, 2 },
    { "float64", MbFloat64, 4 }
  };

  for (unsigned int ix = 0; ix < sizeof(types) / sizeof(types[0]); ix++)
  {
    if (((int) strlen(types[ix].name) == nameLen) && (strncmp(types[ix].name, name, nameLen) == 0))
    {
      *typeP = types[ix].type;
      *regsP = types[ix].regs;
      return true;
    }
  }

  return false;
}



// -----------------------------------------------------------------------------
//
// pointParse - an endpoint into a ModbusPoint's ADDRESS; false if it is not one
//
// [unit/<n>/]<table>/<address> - where the value is, and nothing else: the endpoint is the Channel's
// identity. How to read it comes in channelInfo (pointInfo). The address is 0-based, or the 1-based
// 1xxxx/3xxxx/4xxxx form of the device manuals, recognised by its range.
//
static bool pointParse(const ModbusServer* sP, const char* endpoint, ModbusPoint* pP)
{
  memset(pP, 0, sizeof(*pP));
  pP->scale    = 1;
  pP->unit     = sP->unit;
  pP->pollMs   = sP->pollMs;
  strcpy(pP->order, "ABCD");

  if (strlen(endpoint) >= MODBUS_ENDPOINT_SIZE)
    return false;

  const char* p = endpoint;

  if (strncmp(p, "unit/", 5) == 0)
  {
    char* end;
    long  unit = strtol(p + 5, &end, 10);

    if ((p[5] < '0') || (p[5] > '9') || (*end != '/') || (unit > 255))
      return false;

    pP->unit = (int) unit;
    p        = end + 1;
  }

  const char* slash = strchr(p, '/');
  if (slash == NULL)
    return false;

  int tableLen = slash - p;
  if      ((tableLen == 4) && (strncmp(p, "coil", 4) == 0))      pP->table = MbCoil;
  else if ((tableLen == 8) && (strncmp(p, "discrete", 8) == 0))  pP->table = MbDiscrete;
  else if ((tableLen == 7) && (strncmp(p, "holding", 7) == 0))   pP->table = MbHolding;
  else if ((tableLen == 5) && (strncmp(p, "input", 5) == 0))     pP->table = MbInput;
  else
    return false;

  char* end;
  long  address = strtol(slash + 1, &end, 10);
  if ((slash[1] < '0') || (slash[1] > '9') || (*end != 0))
    return false;                                      // nothing after the address - see channelInfo

  if      ((pP->table == MbHolding)  && (address >= 400001) && (address <= 465536)) address -= 400001;
  else if ((pP->table == MbHolding)  && (address >= 40001)  && (address <= 49999))  address -= 40001;
  else if ((pP->table == MbInput)    && (address >= 300001) && (address <= 365536)) address -= 300001;
  else if ((pP->table == MbInput)    && (address >= 30001)  && (address <= 39999))  address -= 30001;
  else if ((pP->table == MbDiscrete) && (address >= 10001)  && (address <= 19999))  address -= 10001;

  if (address > 65535)
    return false;

  pP->address = (int) address;
  pP->type    = ((pP->table == MbCoil) || (pP->table == MbDiscrete)) ? MbBool : MbUint16;
  pP->regs    = 1;

  return true;
}



// -----------------------------------------------------------------------------
//
// numberParse - a channelInfo value that is a number, the whole of it, and not under min
//
static bool numberParse(const char* s, double min, double* valueP)
{
  char* end;

  *valueP = strtod(s, &end);
  return (end != s) && (*end == 0) && (isfinite(*valueP) != 0) && (*valueP >= min);
}



// -----------------------------------------------------------------------------
//
// pointInfo - the Channel's channelInfo into a ModbusPoint: how to read and carry the value
//
// [{"key": "type", "value": "float32"}, {"key": "order", "value": "CDAB"}, {"key": "scale", "value": "0.01"},
//  {"key": "offset", ...}, {"key": "poll", "value": "1000"}, {"key": "deadband", "value": "0.5"}]
//
// An unknown key, or a value that does not fit, is BRIDGE_BAD_INPUT - and the Channel is refused: a register read
// with the wrong type is a wrong value, not a default. BRIDGE_ERR: no memory
//
static int pointInfo(const char* info, ModbusPoint* pP, const char** whyP)
{
  if (info == NULL)
    return BRIDGE_OK;

  CorAlloc ka;
  CorJson  cj;
  char     buf[4096];
  char*    text = strdup(info);
  double   poll = pP->pollMs;

  if (text == NULL)
    return BRIDGE_ERR;

  corAllocBufferInit(&ka, buf, sizeof(buf), 4096, NULL, "modbus channelInfo");
  corJsonCreate(&cj, &ka);

  CorNode* arrayP = corJsonParse(&cj, text);
  bool     ok     = (arrayP != NULL) && (arrayP->type == CorArray);

  for (CorNode* pairP = (ok == true) ? arrayP->value.head : NULL; (pairP != NULL) && (ok == true); pairP = pairP->next)
  {
    CorNode*    keyP  = corTreeLookup(pairP, "key");
    CorNode*    valP  = corTreeLookup(pairP, "value");
    const char* key   = ((keyP != NULL) && (keyP->type == CorString)) ? keyP->value.s : "";
    const char* val   = ((valP != NULL) && (valP->type == CorString)) ? valP->value.s : "";
    int         valLen = strlen(val);

    if (strcmp(key, "type") == 0)
    {
      ok = (typeFromName(val, valLen, &pP->type, &pP->regs) == true) &&
           (((pP->table == MbCoil) || (pP->table == MbDiscrete)) == (pP->type == MbBool));   // a bit is a bool, a register is not
      if (ok == false) *whyP = "type";
    }
    else if (strcmp(key, "order") == 0)
    {
      ok = (valLen == 4) && ((strcmp(val, "ABCD") == 0) || (strcmp(val, "CDAB") == 0) || (strcmp(val, "BADC") == 0) || (strcmp(val, "DCBA") == 0));
      if (ok == true) strcpy(pP->order, val); else *whyP = "order";
    }
    else if (strcmp(key, "scale")    == 0) { ok = numberParse(val, -INFINITY, &pP->scale) && (pP->scale != 0);  if (ok == false) *whyP = "scale";    }
    else if (strcmp(key, "offset")   == 0) { ok = numberParse(val, -INFINITY, &pP->offset);                     if (ok == false) *whyP = "offset";   }
    else if (strcmp(key, "poll")     == 0) { ok = numberParse(val, 0, &poll) && (poll <= INT_MAX);              if (ok == false) *whyP = "poll";     }
    else if (strcmp(key, "deadband") == 0) { ok = numberParse(val, 0, &pP->deadband);                           if (ok == false) *whyP = "deadband"; }
    else
    {
      ok    = false;
      *whyP = "an unknown key";
    }
  }

  if ((ok == true) && (pP->address + pP->regs > 65536))
  {
    ok    = false;
    *whyP = "the address range";
  }

  pP->pollMs = (int) poll;

  corAllocBufferReset(&ka, false);
  free(text);

  return (ok == true) ? BRIDGE_OK : BRIDGE_BAD_INPUT;
}



// -----------------------------------------------------------------------------
//
// wordsToBytes - the registers of a value, in the byte order ABCD (A = most significant) says
//
// A Modbus register is big-endian on the wire (A B). Multi-register values come in four orders:
// ABCD (big-endian words, big-endian bytes), CDAB (word-swapped - the common "Modicon" order), BADC
// (byte-swapped), DCBA (little-endian). For 4-register float64 the pattern repeats per 32 bits.
//
static void wordsToBytes(const uint8_t* wire, int regs, const char* order, uint8_t* out)
{
  for (int half = 0; half < regs; half += 2)
  {
    const uint8_t* w = &wire[half * 2];
    uint8_t*       o = &out[half * 2];

    if (regs == 1)
    {
      o[0] = w[0];
      o[1] = w[1];
      return;
    }

    if      (strcmp(order, "ABCD") == 0) { o[0] = w[0]; o[1] = w[1]; o[2] = w[2]; o[3] = w[3]; }
    else if (strcmp(order, "CDAB") == 0) { o[0] = w[2]; o[1] = w[3]; o[2] = w[0]; o[3] = w[1]; }
    else if (strcmp(order, "BADC") == 0) { o[0] = w[1]; o[1] = w[0]; o[2] = w[3]; o[3] = w[2]; }
    else                                 { o[0] = w[3]; o[1] = w[2]; o[2] = w[1]; o[3] = w[0]; }
  }

  //
  // float64 in CDAB etc: the two 32-bit halves were each reordered above; which half comes first is
  // the same question once more - for CDAB and DCBA the second half is the most significant.
  //
  if ((regs == 4) && ((strcmp(order, "CDAB") == 0) || (strcmp(order, "DCBA") == 0)))
  {
    uint8_t tmp[4];
    memcpy(tmp, out, 4);
    memcpy(out, out + 4, 4);
    memcpy(out + 4, tmp, 4);
  }
}



// -----------------------------------------------------------------------------
//
// bytesToWords - the inverse of wordsToBytes, for a write
//
static void bytesToWords(const uint8_t* value, int regs, const char* order, uint8_t* wire)
{
  uint8_t v[8];
  memcpy(v, value, regs * 2);

  if ((regs == 4) && ((strcmp(order, "CDAB") == 0) || (strcmp(order, "DCBA") == 0)))
  {
    uint8_t tmp[4];
    memcpy(tmp, v, 4);
    memcpy(v, v + 4, 4);
    memcpy(v + 4, tmp, 4);
  }

  for (int half = 0; half < regs; half += 2)
  {
    const uint8_t* o = &v[half * 2];
    uint8_t*       w = &wire[half * 2];

    if (regs == 1)
    {
      w[0] = o[0];
      w[1] = o[1];
      return;
    }

    // Each of the four orders is its own inverse
    if      (strcmp(order, "ABCD") == 0) { w[0] = o[0]; w[1] = o[1]; w[2] = o[2]; w[3] = o[3]; }
    else if (strcmp(order, "CDAB") == 0) { w[0] = o[2]; w[1] = o[3]; w[2] = o[0]; w[3] = o[1]; }
    else if (strcmp(order, "BADC") == 0) { w[0] = o[1]; w[1] = o[0]; w[2] = o[3]; w[3] = o[2]; }
    else                                 { w[0] = o[3]; w[1] = o[2]; w[2] = o[1]; w[3] = o[0]; }
  }
}



// -----------------------------------------------------------------------------
//
// decode - the raw bytes of a register value (most significant first) into a number
//
static double decode(const uint8_t* b, ModbusType type)
{
  switch (type)
  {
  case MbInt16:   return (int16_t)  ((b[0] << 8) | b[1]);
  case MbUint16:  return (uint16_t) ((b[0] << 8) | b[1]);
  case MbInt32:   return (int32_t)  (((uint32_t) b[0] << 24) | ((uint32_t) b[1] << 16) | ((uint32_t) b[2] << 8) | b[3]);
  case MbUint32:  return (uint32_t) (((uint32_t) b[0] << 24) | ((uint32_t) b[1] << 16) | ((uint32_t) b[2] << 8) | b[3]);
  case MbFloat32:
  {
    uint32_t u = ((uint32_t) b[0] << 24) | ((uint32_t) b[1] << 16) | ((uint32_t) b[2] << 8) | b[3];
    float    f;
    memcpy(&f, &u, 4);
    return f;
  }
  default:                                            // MbFloat64
  {
    uint64_t u = 0;
    for (int ix = 0; ix < 8; ix++)
      u = (u << 8) | b[ix];
    double d;
    memcpy(&d, &u, 8);
    return d;
  }
  }
}



// -----------------------------------------------------------------------------
//
// encode - a number into the raw bytes of a register value (most significant first); false if it does not fit
//
// An integer register gets the nearest integer: 21.3 with a scale of 0.1 is 212.99999999999997 here, and 213 in the device.
//
static bool encode(double v, ModbusType type, uint8_t* b)
{
  if ((type != MbFloat32) && (type != MbFloat64))
    v = round(v);

  switch (type)
  {
  case MbInt16:
  case MbUint16:
  {
    if ((type == MbInt16) ? ((v < -32768) || (v > 32767)) : ((v < 0) || (v > 65535)))
      return false;
    uint16_t u = (type == MbInt16) ? (uint16_t) (int16_t) v : (uint16_t) v;
    b[0] = u >> 8;
    b[1] = u & 0xFF;
    return true;
  }

  case MbInt32:
  case MbUint32:
  case MbFloat32:
  {
    uint32_t u;
    if (type == MbFloat32)
    {
      float f = (float) v;
      if (isfinite(f) == 0)
        return false;
      memcpy(&u, &f, 4);
    }
    else
    {
      if ((type == MbInt32) ? ((v < -2147483648.0) || (v > 2147483647.0)) : ((v < 0) || (v > 4294967295.0)))
        return false;
      u = (type == MbInt32) ? (uint32_t) (int32_t) v : (uint32_t) v;
    }
    b[0] = u >> 24; b[1] = (u >> 16) & 0xFF; b[2] = (u >> 8) & 0xFF; b[3] = u & 0xFF;
    return true;
  }

  default:                                            // MbFloat64
  {
    uint64_t u;
    if (isfinite(v) == 0)
      return false;
    memcpy(&u, &v, 8);
    for (int ix = 7; ix >= 0; ix--)
    {
      b[ix] = u & 0xFF;
      u   >>= 8;
    }
    return true;
  }
  }
}



// -----------------------------------------------------------------------------
//
// connectServer - (re)connect, with send and receive timeouts; false if the server is not there
//
static bool connectServer(ModbusConn* cnP)
{
  if (cnP->sock >= 0)
    return true;

  char             portString[16];
  struct addrinfo  hints;
  struct addrinfo* resP = NULL;

  memset(&hints, 0, sizeof(hints));
  hints.ai_family   = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  snprintf(portString, sizeof(portString), "%d", cnP->server.port);

  if (getaddrinfo(cnP->server.host, portString, &hints, &resP) != 0)
    return false;

  for (struct addrinfo* aP = resP; aP != NULL; aP = aP->ai_next)
  {
    int fd = socket(aP->ai_family, aP->ai_socktype, aP->ai_protocol);
    if (fd < 0)
      continue;

    struct timeval tv = { cnP->server.timeoutMs / 1000, (cnP->server.timeoutMs % 1000) * 1000 };
    int            one = 1;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

    if (connect(fd, aP->ai_addr, aP->ai_addrlen) == 0)
    {
      cnP->sock = fd;
      break;
    }
    close(fd);
  }

  freeaddrinfo(resP);
  return cnP->sock >= 0;
}



// -----------------------------------------------------------------------------
//
// disconnect -
//
static void disconnect(ModbusConn* cnP)
{
  if (cnP->sock >= 0)
    close(cnP->sock);
  cnP->sock = -1;
}



// -----------------------------------------------------------------------------
//
// recvAll - exactly n bytes, or false: errno is EAGAIN after a timeout, anything else if the connection is gone
//
static bool recvAll(ModbusConn* cnP, uint8_t* buf, int n)
{
  int got = 0;

  while (got < n)
  {
    int r = recv(cnP->sock, buf + got, n - got, 0);
    if (r == 0)
      errno = ECONNRESET;
    if (r <= 0)
      return false;
    got += r;
  }

  return true;
}



// -----------------------------------------------------------------------------
//
// transact - one request, one response: the status ("ok", "timeout", "illegalAddress", ...)
//
// pdu in, the response PDU (function code onwards) out. On anything but a well-formed response the
// connection is dropped - a Modbus TCP stream that lost its framing cannot be trusted again - and
// the next request reconnects.
//
// Many devices close a connection after a time without requests, or after each answer. If the one from the last request is
// gone, or goes before this one is answered, the request is made once more on a new one: a read, or a write of the same value
//
static const char* transact(ModbusConn* cnP, int unit, const uint8_t* pdu, int pduLen, uint8_t* resp, int* respLenP)
{
  static const char* exceptionName[] =
  {
    "exception0", "illegalFunction", "illegalAddress", "illegalValue", "deviceFailure",
    "acknowledge", "deviceBusy", "exception7", "memoryParityError", "exception9",
    "gatewayPathUnavailable", "gatewayTargetFailed"
  };

  //
  // Closed already, or bytes nobody asked for - the framing is lost
  //
  if (cnP->sock >= 0)
  {
    uint8_t b;
    if ((recv(cnP->sock, &b, 1, MSG_PEEK | MSG_DONTWAIT) >= 0) || ((errno != EAGAIN) && (errno != EWOULDBLOCK)))
      disconnect(cnP);
  }

  bool     old = (cnP->sock >= 0);
  uint8_t  header[7];
  uint8_t  frame[7 + 260];
  uint16_t tid = ++cnP->transaction;

  frame[0] = tid >> 8;
  frame[1] = tid & 0xFF;
  frame[2] = 0;                                       // protocol id: Modbus
  frame[3] = 0;
  frame[4] = (pduLen + 1) >> 8;                       // length: unit id + PDU
  frame[5] = (pduLen + 1) & 0xFF;
  frame[6] = (uint8_t) unit;
  memcpy(&frame[7], pdu, pduLen);

  while (true)
  {
    if (connectServer(cnP) == false)
      return "unreachable";

    bool sent = (send(cnP->sock, frame, 7 + pduLen, MSG_NOSIGNAL) == 7 + pduLen);

    if ((sent == true) && (recvAll(cnP, header, 7) == true))
      break;

    bool gone = (errno != EAGAIN) && (errno != EWOULDBLOCK);

    disconnect(cnP);
    if ((old == false) || (gone == false))
      return (sent == true) ? "timeout" : "unreachable";
    old = false;
  }

  int len = (header[4] << 8) | header[5];
  if ((((header[0] << 8) | header[1]) != tid) || (header[2] != 0) || (header[3] != 0) || (len < 2) || (len > 254))
  {
    disconnect(cnP);
    return "badResponse";
  }

  if (recvAll(cnP, resp, len - 1) == false)
  {
    disconnect(cnP);
    return "timeout";
  }

  *respLenP = len - 1;

  if ((resp[0] == (pdu[0] | 0x80)) && (len >= 3))
    return (resp[1] < sizeof(exceptionName) / sizeof(exceptionName[0])) ? exceptionName[resp[1]] : "exception";

  if (resp[0] != pdu[0])
  {
    disconnect(cnP);
    return "badResponse";
  }

  return "ok";
}



// -----------------------------------------------------------------------------
//
// pointRead - poll one point: "ok" and the value as JSON, or the reason it could not be read
//
// A float register can hold what JSON has no number for (NaN: many devices say "no sensor" with it): "notANumber"
//
static const char* pointRead(ModbusConn* cnP, ModbusPoint* pP, double* valueP, char* json, int jsonSize)
{
  static const uint8_t readFc[] = { 1, 2, 3, 4 };    // by ModbusTable
  uint8_t              pdu[5];
  uint8_t              resp[260];
  int                  respLen = 0;
  int                  count   = ((pP->table == MbCoil) || (pP->table == MbDiscrete)) ? 1 : pP->regs;

  pdu[0] = readFc[pP->table];
  pdu[1] = pP->address >> 8;
  pdu[2] = pP->address & 0xFF;
  pdu[3] = count >> 8;
  pdu[4] = count & 0xFF;

  const char* status = transact(cnP, pP->unit, pdu, 5, resp, &respLen);
  if (strcmp(status, "ok") != 0)
    return status;

  if ((pP->table == MbCoil) || (pP->table == MbDiscrete))
  {
    if ((respLen < 3) || (resp[1] < 1))
      return "badResponse";

    *valueP = resp[2] & 1;
    snprintf(json, jsonSize, "%s", (*valueP != 0) ? "true" : "false");
  }
  else
  {
    if ((respLen < 2 + count * 2) || (resp[1] != count * 2))
      return "badResponse";

    uint8_t bytes[8];
    wordsToBytes(&resp[2], count, pP->order, bytes);
    *valueP = decode(bytes, pP->type) * pP->scale + pP->offset;

    if (isfinite(*valueP) == 0)
      return "notANumber";

    snprintf(json, jsonSize, "%.15g", *valueP);
  }

  return "ok";
}



// -----------------------------------------------------------------------------
//
// Upcall - what report() decided to tell the broker, made AFTER the lock is released
//
// The broker's sampleIn does the NGSI-LD work - an attribute write, notifications - and may call back
// into the plugin (a publish) on this same thread; doing that with the mutex held would deadlock.
//
typedef struct Upcall
{
  bool  send;
  char  endpoint[MODBUS_ENDPOINT_SIZE];
  char  json[64];
  char  meta[96];                                     // empty: sampleIn, else sampleMetaIn
} Upcall;



// -----------------------------------------------------------------------------
//
// report - decide what a poll (value or failure) has to tell the broker, if anything; under the lock
//
// A value goes in when it differs from the last one reported by more than the deadband. A failure
// is said once, when the status changes - as meta (modbusStatus) on the last known value, which is
// still the best thing anybody has. Back to "ok", the value that came back says so in the same way.
//
static void report(ModbusConn* cnP, ModbusPoint* pP, const char* status, double value, const char* json, Upcall* upP)
{
  bool ok            = (strcmp(status, "ok") == 0);
  bool statusChanged = (pP->status == NULL) ? (ok == false) : (strcmp(pP->status, status) != 0);
  bool metaPossible  = (brokerP->abiVersion >= 6) && (brokerP->sampleMetaIn != NULL);

  upP->send    = false;
  upP->meta[0] = 0;
  snprintf(upP->endpoint, sizeof(upP->endpoint), "%s", pP->endpoint);

  if (ok == true)
  {
    bool changed = (pP->reported == false) || (fabs(value - pP->last) > pP->deadband) ||
                   ((pP->deadband == 0) && (value != pP->last));

    if ((changed == false) && (statusChanged == false))
      return;

    if (changed == true)
    {
      pP->last     = value;
      pP->reported = true;
      snprintf(pP->lastJson, sizeof(pP->lastJson), "%s", json);
    }

    upP->send = true;
    snprintf(upP->json, sizeof(upP->json), "%s", pP->lastJson);
    if ((statusChanged == true) && (metaPossible == true))
      snprintf(upP->meta, sizeof(upP->meta), "{\"modbusStatus\":\"ok\"}");

    pP->status = "ok";
    return;
  }

  if (statusChanged == false)
    return;

  pP->status = status;
  COR_W("modbus '%s': %s: %s", cnP->alias, pP->endpoint, status);

  if ((pP->reported == true) && (metaPossible == true))
  {
    upP->send = true;
    snprintf(upP->json, sizeof(upP->json), "%s", pP->lastJson);
    snprintf(upP->meta, sizeof(upP->meta), "{\"modbusStatus\":\"%s\"}", status);
  }
}



// -----------------------------------------------------------------------------
//
// upcall - what report() decided, now that the lock is released
//
static void upcall(ModbusConn* cnP, const Upcall* upP)
{
  if (upP->send == false)
    return;

  if (upP->meta[0] != 0)
    brokerP->sampleMetaIn(cnP->alias, upP->endpoint, upP->json, upP->meta, nowNs());
  else
    brokerP->sampleIn(cnP->alias, upP->endpoint, upP->json, nowNs());
}



// -----------------------------------------------------------------------------
//
// ioLoop - the Bridge's one thread: queued writes first, then whatever polls are due
//
// Stopped (running false) between two requests: with a device that does not answer, each of them takes the timeout.
//
static void* ioLoop(void* vP)
{
  ModbusConn* cnP = (ModbusConn*) vP;

  pthread_mutex_lock(&cnP->startMtx);                 // the one before this has ended
  pthread_mutex_unlock(&cnP->startMtx);

  while (cnP->running == true)
  {
    //
    // Writes - the client is waiting for its value to reach the device, a poll can wait
    //
    while (cnP->running == true)
    {
      pthread_mutex_lock(&cnP->mtx);
      ModbusWrite* wP = cnP->writeHead;
      if (wP != NULL)
      {
        cnP->writeHead = wP->next;
        if (cnP->writeHead == NULL)
          cnP->writeTail = NULL;
      }
      pthread_mutex_unlock(&cnP->mtx);

      if (wP == NULL)
        break;

      uint8_t     resp[260];
      int         respLen = 0;
      const char* status  = transact(cnP, wP->unit, wP->pdu, wP->pduLen, resp, &respLen);

      if (strcmp(status, "ok") != 0)
        COR_W("modbus '%s': write to %s: %s", cnP->alias, wP->endpoint, status);

      free(wP->endpoint);
      free(wP);
    }

    //
    // Polls - the points that are due, one request each (v1; batching contiguous registers of one
    // unit into one read is the next step - see doc/modbus-bridge.md § 2.2)
    //
    int64_t now      = nowMs();
    int64_t nextDue  = now + 50;                      // writes are picked up within 50 ms

    for (int ix = 0; (ix < MODBUS_POINTS_MAX) && (cnP->running == true); ix++)
    {
      pthread_mutex_lock(&cnP->mtx);
      bool due = cnP->points[ix].inUse && (cnP->points[ix].pollMs > 0) && (cnP->points[ix].dueMs <= now);
      ModbusPoint point;
      if (due)
        point = cnP->points[ix];
      pthread_mutex_unlock(&cnP->mtx);

      if (due == false)
        continue;

      double      value = 0;
      char        json[64];
      const char* status = pointRead(cnP, &point, &value, json, sizeof(json));

      Upcall up = { .send = false };

      pthread_mutex_lock(&cnP->mtx);
      if (cnP->points[ix].inUse && (cnP->points[ix].generation == point.generation))   // not deleted (or replaced) meanwhile
      {
        report(cnP, &cnP->points[ix], status, value, json, &up);
        cnP->points[ix].dueMs = nowMs() + cnP->points[ix].pollMs;
        if (cnP->points[ix].dueMs < nextDue)
          nextDue = cnP->points[ix].dueMs;
      }
      pthread_mutex_unlock(&cnP->mtx);

      upcall(cnP, &up);
    }

    int64_t sleepMs = nextDue - nowMs();
    if (sleepMs > 0)
    {
      struct timespec ts = { 0, sleepMs * 1000000 };
      nanosleep(&ts, NULL);
    }
  }

  disconnect(cnP);
  return NULL;
}



// -----------------------------------------------------------------------------
//
// serverParse - a Bridge's "server" ({ host, port, unit, pollMs, timeoutMs }) into *sP, which holds the defaults
//
// strict (bridgeOptions, over the API): a member of the wrong type or range, or one that is not a member, is false
// and why - the client is told at once. Not strict (the configuration file): such a member is said in the log and
// left out, the rest taken - a file is read at start, and a broker refusing to start over a typo is worse.
//
static bool serverParse(CorNode* serverP, ModbusServer* sP, bool strict, char* why, int whySize)
{
  for (CorNode* nP = serverP->value.head; nP != NULL; nP = nP->next)
  {
    const char* name    = nP->name;
    const char* problem = NULL;
    int         min     = 1;
    int         max     = 3600 * 1000;
    int*        intP    = NULL;

    if (strcmp(name, "host") == 0)
    {
      if ((nP->type != CorString) || (nP->value.s[0] == 0) || (strlen(nP->value.s) >= sizeof(sP->host)))
        problem = "a host name or address";
      else
        snprintf(sP->host, sizeof(sP->host), "%s", nP->value.s);
    }
    else if (strcmp(name, "port")      == 0) { intP = &sP->port;      max = 65535; }
    else if (strcmp(name, "unit")      == 0) { intP = &sP->unit;      min = 0; max = 255; }
    else if (strcmp(name, "pollMs")    == 0)   intP = &sP->pollMs;
    else if (strcmp(name, "timeoutMs") == 0)   intP = &sP->timeoutMs;
    else
      problem = "not a member (host, port, unit, pollMs, timeoutMs)";

    if (intP != NULL)
    {
      if ((nP->type != CorInt) || (nP->value.i < min) || (nP->value.i > max))
        problem = (max == 65535) ? "an integer 1-65535" : (max == 255) ? "an integer 0-255" : "an integer of milliseconds, 1 or more";
      else
        *intP = (int) nP->value.i;
    }

    if (problem == NULL)
      continue;

    snprintf(why, whySize, "server.%s: %s", name, problem);

    if (strict == true)
      return false;

    COR_E("modbus: the bridge configuration's %s - left out", why);
  }

  return true;
}



// -----------------------------------------------------------------------------
//
// configRead - the plugin's own Bridge's part of the configuration file ("modbus.server")
//
static void configRead(const char* configFile)
{
  if (configFile == NULL)
    return;

  FILE* fP = fopen(configFile, "r");
  if (fP == NULL)
    return;

  //
  // All of it: the file holds every bridge's Channels (the broker takes up to 4 MiB), and a cut-off text
  // does not parse - which left the server at its defaults (127.0.0.1:502) without a word
  //
  char* text = NULL;
  long  size = (fseek(fP, 0, SEEK_END) == 0) ? ftell(fP) : -1;

  if ((size >= 0) && (fseek(fP, 0, SEEK_SET) == 0) && ((text = malloc(size + 1)) != NULL))
  {
    if (fread(text, 1, size, fP) == (size_t) size)
      text[size] = 0;
    else
    {
      free(text);
      text = NULL;
    }
  }
  fclose(fP);

  if (text == NULL)
  {
    COR_E("modbus: cannot read the bridge configuration '%s'", configFile);
    return;
  }

  CorAlloc ka;
  CorJson  cj;
  char     buf[16 * 1024];
  char     why[256];

  corAllocBufferInit(&ka, buf, sizeof(buf), 16 * 1024, NULL, "modbus");
  corJsonCreate(&cj, &ka);

  CorNode* rootP   = corJsonParse(&cj, text);
  CorNode* bridgeP = (rootP != NULL) ? corTreeLookup(rootP, "modbus") : NULL;
  CorNode* serverP = (bridgeP != NULL) ? corTreeLookup(bridgeP, "server") : NULL;

  if ((serverP != NULL) && (serverP->type == CorObject))
    serverParse(serverP, &fileConn.server, false, why, sizeof(why));

  corAllocBufferReset(&ka, false);
  free(text);                                         // after the tree: its strings point into it
}



// -----------------------------------------------------------------------------
//
// connStart - a Bridge's I/O thread up
//
static int connStart(ModbusConn* cnP, char* why, int whySize)
{
  cnP->running = true;

  if (pthread_create(&cnP->ioThread, NULL, ioLoop, cnP) != 0)
  {
    cnP->running = false;
    snprintf(why, whySize, "cannot start the I/O thread");
    return BRIDGE_ERR;
  }

  COR_V("modbus '%s': server %s:%d, unit %d, poll %d ms, timeout %d ms", cnP->alias,
        cnP->server.host, cnP->server.port, cnP->server.unit, cnP->server.pollMs, cnP->server.timeoutMs);
  return BRIDGE_OK;
}



// -----------------------------------------------------------------------------
//
// connStop - a Bridge's I/O thread down (it closes the socket), its Channels and queued writes dropped
//
static void connStop(ModbusConn* cnP)
{
  if (cnP->running == true)
  {
    cnP->running = false;
    pthread_join(cnP->ioThread, NULL);
  }

  pthread_mutex_lock(&cnP->mtx);
  for (int ix = 0; ix < MODBUS_POINTS_MAX; ix++)
  {
    if (cnP->points[ix].inUse)
      free(cnP->points[ix].endpoint);
    cnP->points[ix].inUse = false;
  }
  while (cnP->writeHead != NULL)
  {
    ModbusWrite* wP = cnP->writeHead;
    cnP->writeHead = wP->next;
    free(wP->endpoint);
    free(wP);
  }
  cnP->writeTail = NULL;
  pthread_mutex_unlock(&cnP->mtx);
}



// -----------------------------------------------------------------------------
//
// modbusInit -
//
static int modbusInit(const char* configFile, const BridgeBroker* _brokerP)
{
  char why[128];

  brokerP = _brokerP;
  configRead(configFile);

  if (connStart(&fileConn, why, sizeof(why)) != BRIDGE_OK)
  {
    COR_E("modbus: %s", why);
    return BRIDGE_ERR;
  }

  return BRIDGE_OK;
}



// -----------------------------------------------------------------------------
//
// modbusClose - the broker has taken every Bridge made over its API down already (bridgeDel)
//
static void modbusClose(void)
{
  connStop(&fileConn);
}



// -----------------------------------------------------------------------------
//
// connChannelAdd - a Channel: its endpoint (the address) and its channelInfo (how to read it)
//
static int connChannelAdd(ModbusConn* cnP, const char* endpoint, BridgeChannelKind kind, BridgeDirection direction, const char* info)
{
  if (kind != BridgeChannelTopic)
    return BRIDGE_UNSUPPORTED;                          // a read-on-demand Service is v2 (doc § 3.5)

  ModbusPoint point;
  if (pointParse(&cnP->server, endpoint, &point) == false)
  {
    COR_E("modbus '%s': '%s' is not a Modbus address ([unit/<n>/]coil|discrete|holding|input/<address>) - how to read it goes in channelInfo", cnP->alias, endpoint);
    return BRIDGE_BAD_INPUT;
  }

  const char* why = "the array of {key, value}";
  int         r   = pointInfo(info, &point, &why);
  if (r == BRIDGE_ERR)
  {
    COR_E("modbus '%s': '%s': out of memory", cnP->alias, endpoint);
    return BRIDGE_ERR;
  }
  if (r != BRIDGE_OK)
  {
    COR_E("modbus '%s': '%s': %s in its channelInfo does not fit (keys: type, order, scale, offset, poll, deadband)", cnP->alias, endpoint, why);
    return BRIDGE_BAD_INPUT;
  }

  point.endpoint = strdup(endpoint);
  if (point.endpoint == NULL)
    return BRIDGE_ERR;

  if (direction == BridgeDirectionOut)
    point.pollMs = 0;

  pthread_mutex_lock(&cnP->mtx);
  int free_ = -1;
  for (int ix = 0; ix < MODBUS_POINTS_MAX; ix++)
  {
    if (cnP->points[ix].inUse && (strcmp(cnP->points[ix].endpoint, endpoint) == 0))
    {
      pthread_mutex_unlock(&cnP->mtx);
      free(point.endpoint);
      return BRIDGE_OK;                                // already carried
    }
    if ((free_ == -1) && (cnP->points[ix].inUse == false))
      free_ = ix;
  }

  if (free_ == -1)
  {
    pthread_mutex_unlock(&cnP->mtx);
    free(point.endpoint);
    COR_E("modbus '%s': more than %d endpoints", cnP->alias, MODBUS_POINTS_MAX);
    return BRIDGE_ERR;
  }

  point.inUse      = true;
  point.dueMs      = nowMs();
  point.generation = ++cnP->generations;
  cnP->points[free_] = point;
  pthread_mutex_unlock(&cnP->mtx);

  return BRIDGE_OK;
}



// -----------------------------------------------------------------------------
//
// connChannelDel -
//
static int connChannelDel(ModbusConn* cnP, const char* endpoint)
{
  pthread_mutex_lock(&cnP->mtx);
  for (int ix = 0; ix < MODBUS_POINTS_MAX; ix++)
  {
    if (cnP->points[ix].inUse && (strcmp(cnP->points[ix].endpoint, endpoint) == 0))
    {
      free(cnP->points[ix].endpoint);
      cnP->points[ix].inUse = false;
      pthread_mutex_unlock(&cnP->mtx);
      return BRIDGE_OK;
    }
  }
  pthread_mutex_unlock(&cnP->mtx);
  return BRIDGE_NOT_FOUND;
}



// -----------------------------------------------------------------------------
//
// connPublish - an attribute was written: queue the write to the device
//
// The JSON is the attribute's value: true/false for a coil, a number for a holding register (the
// inverse of the read: (value - offset) / scale, then the type and the word order). Anything else -
// or a read-only table - is BRIDGE_BAD_INPUT, which the broker answers at once.
//
static int connPublish(ModbusConn* cnP, const char* endpoint, const char* json)
{
  pthread_mutex_lock(&cnP->mtx);
  ModbusPoint point;
  bool        found = false;
  for (int ix = 0; ix < MODBUS_POINTS_MAX; ix++)
  {
    if (cnP->points[ix].inUse && (strcmp(cnP->points[ix].endpoint, endpoint) == 0))
    {
      point = cnP->points[ix];
      found = true;
      break;
    }
  }
  pthread_mutex_unlock(&cnP->mtx);

  if (found == false)
    return BRIDGE_NOT_FOUND;

  if ((point.table == MbDiscrete) || (point.table == MbInput))
    return BRIDGE_BAD_INPUT;                           // read-only tables

  while ((*json == ' ') || (*json == '\t') || (*json == '\n') || (*json == '\r'))
    ++json;

  bool   isBool = (strncmp(json, "true", 4) == 0) || (strncmp(json, "false", 5) == 0);
  char*  end;
  double v      = strtod(json, &end);

  if ((point.table == MbCoil) ? (isBool == false) : (end == json))
    return BRIDGE_BAD_INPUT;

  ModbusWrite* wP = (ModbusWrite*) calloc(1, sizeof(ModbusWrite));
  if (wP == NULL)
    return BRIDGE_ERR;

  wP->unit = point.unit;

  if (point.table == MbCoil)
  {
    wP->pdu[0] = 5;                                    // write single coil: FF00 = on, 0000 = off
    wP->pdu[1] = point.address >> 8;
    wP->pdu[2] = point.address & 0xFF;
    wP->pdu[3] = (*json == 't') ? 0xFF : 0x00;
    wP->pdu[4] = 0x00;
    wP->pduLen = 5;
  }
  else
  {
    uint8_t bytes[8];
    if (encode((v - point.offset) / point.scale, point.type, bytes) == false)
    {
      free(wP);
      return BRIDGE_BAD_INPUT;
    }

    if (point.regs == 1)
    {
      wP->pdu[0] = 6;                                  // write single register
      wP->pdu[1] = point.address >> 8;
      wP->pdu[2] = point.address & 0xFF;
      bytesToWords(bytes, 1, point.order, &wP->pdu[3]);
      wP->pduLen = 5;
    }
    else
    {
      wP->pdu[0] = 16;                                 // write multiple registers
      wP->pdu[1] = point.address >> 8;
      wP->pdu[2] = point.address & 0xFF;
      wP->pdu[3] = 0;
      wP->pdu[4] = point.regs;
      wP->pdu[5] = point.regs * 2;
      bytesToWords(bytes, point.regs, point.order, &wP->pdu[6]);
      wP->pduLen = 6 + point.regs * 2;
    }
  }

  wP->endpoint = strdup(endpoint);
  if (wP->endpoint == NULL)
  {
    free(wP);
    return BRIDGE_ERR;
  }

  pthread_mutex_lock(&cnP->mtx);
  if (cnP->writeTail != NULL)
    cnP->writeTail->next = wP;
  else
    cnP->writeHead = wP;
  cnP->writeTail = wP;
  pthread_mutex_unlock(&cnP->mtx);

  return BRIDGE_OK;
}



// -----------------------------------------------------------------------------
//
// The plugin's own Bridge's slots
//
static int modbusChannelAddInfo(const char* endpoint, BridgeChannelKind kind, BridgeDirection direction, const char* info)
{
  return connChannelAdd(&fileConn, endpoint, kind, direction, info);
}

static int modbusChannelAdd(const char* endpoint, BridgeChannelKind kind, BridgeDirection direction)
{
  return connChannelAdd(&fileConn, endpoint, kind, direction, NULL);   // a host from before ABI 9: no channelInfo
}

static int modbusChannelDel(const char* endpoint)
{
  return connChannelDel(&fileConn, endpoint);
}

static int modbusPublish(const char* endpoint, const char* json)
{
  return connPublish(&fileConn, endpoint, json);
}



#if BRIDGE_ABI_VERSION >= 17
// -----------------------------------------------------------------------------
//
// optionsServer - a Bridge's bridgeOptions (bridgeAdd, bridgeUpdate) into *sP: { "server": { "host", ... } } as the
// file's "modbus.server", strictly. A Bridge over the API is a device of its own: server.host is mandatory
//
static bool optionsServer(const char* configJson, ModbusServer* sP, char* why, int whySize)
{
  char* text = strdup(configJson);

  if (text == NULL)
  {
    snprintf(why, whySize, "out of memory");
    return false;
  }

  CorAlloc ka;
  CorJson  cj;
  char     buf[8 * 1024];
  bool     ok = false;

  corAllocBufferInit(&ka, buf, sizeof(buf), 8 * 1024, NULL, "modbus bridgeOptions");
  corJsonCreate(&cj, &ka);

  CorNode* rootP   = corJsonParse(&cj, text);
  CorNode* serverP = ((rootP != NULL) && (rootP->type == CorObject)) ? corTreeLookup(rootP, "server") : NULL;

  *sP = (ModbusServer) { "", 502, 1, 1000, 500 };

  if ((serverP == NULL) || (serverP->type != CorObject))
    snprintf(why, whySize, "bridgeOptions.server is missing - { \"server\": { \"host\": \"10.0.0.5\", \"port\": 502 } }");
  else if (serverParse(serverP, sP, true, why, whySize) == false)
    ok = false;
  else if (sP->host[0] == 0)
    snprintf(why, whySize, "server.host is mandatory - the device's name or address");
  else
    ok = true;

  for (CorNode* nP = ((rootP != NULL) && (rootP->type == CorObject)) ? rootP->value.head : NULL; (ok == true) && (nP != NULL); nP = nP->next)
  {
    if (strcmp(nP->name, "server") != 0)
    {
      snprintf(why, whySize, "'%s' is not a member of a modbus Bridge's bridgeOptions (server)", nP->name);
      ok = false;
    }
  }

  corAllocBufferReset(&ka, false);
  free(text);
  return ok;
}



// -----------------------------------------------------------------------------
//
// modbusBridgeAdd - a Bridge over the broker's API: a device of its own, its own connection and I/O thread
//
static int modbusBridgeAdd(const char* alias, const char* configJson, void** instancePP, char* errBuf, int errBufLen)
{
  ModbusServer server;

  if (optionsServer(configJson, &server, errBuf, errBufLen) == false)
    return BRIDGE_BAD_INPUT;

  ModbusConn* cnP = calloc(1, sizeof(ModbusConn));

  if ((cnP == NULL) || ((cnP->alias = strdup(alias)) == NULL))
  {
    if (cnP != NULL) free(cnP);
    snprintf(errBuf, errBufLen, "out of memory");
    return BRIDGE_ERR;
  }

  cnP->server = server;
  cnP->sock   = -1;
  pthread_mutex_init(&cnP->mtx, NULL);
  pthread_mutex_init(&cnP->startMtx, NULL);

  int r = connStart(cnP, errBuf, errBufLen);

  if (r != BRIDGE_OK)
  {
    pthread_mutex_destroy(&cnP->mtx);
    pthread_mutex_destroy(&cnP->startMtx);
    free(cnP->alias);
    free(cnP);
    return r;
  }

  *instancePP = cnP;
  return BRIDGE_OK;
}



// -----------------------------------------------------------------------------
//
// modbusBridgeUpdate - new bridgeOptions: options that do not read leave the Bridge as it was; else its thread
// stops, its Channels go (the broker hands them over again on BRIDGE_OK) and it starts on the new server
//
// Connecting is lazy - the first poll or write - so there is nothing to try before the swap: a device that is not
// there is said as for the file's Bridge, as modbusStatus "unreachable" on the values.
//
static int modbusBridgeUpdate(void* instanceP, const char* configJson, char* errBuf, int errBufLen)
{
  ModbusConn*  cnP = (ModbusConn*) instanceP;
  ModbusServer server;

  if (optionsServer(configJson, &server, errBuf, errBufLen) == false)
    return BRIDGE_BAD_INPUT;

  //
  // The new thread first - it waits for startMtx: if it cannot be had, the Bridge goes on as it is, Channels and all
  //
  pthread_t ioThread;

  pthread_mutex_lock(&cnP->startMtx);

  if (pthread_create(&ioThread, NULL, ioLoop, cnP) != 0)
  {
    pthread_mutex_unlock(&cnP->startMtx);
    snprintf(errBuf, errBufLen, "cannot start the I/O thread");
    return BRIDGE_ERR;
  }

  connStop(cnP);
  cnP->server   = server;
  cnP->ioThread = ioThread;
  cnP->running  = true;
  pthread_mutex_unlock(&cnP->startMtx);

  return BRIDGE_OK;
}



// -----------------------------------------------------------------------------
//
// modbusBridgeDel -
//
static void modbusBridgeDel(void* instanceP)
{
  ModbusConn* cnP = (ModbusConn*) instanceP;

  connStop(cnP);
  pthread_mutex_destroy(&cnP->mtx);
  pthread_mutex_destroy(&cnP->startMtx);
  free(cnP->alias);
  free(cnP);
}



// -----------------------------------------------------------------------------
//
// A Bridge's slots - as the plugin's own Bridge's
//
static int modbusInstChannelAdd(void* instanceP, const char* endpoint, BridgeChannelType type, BridgeChannelKind kind, BridgeDirection direction, const char* info)
{
  (void) type;
  return connChannelAdd((ModbusConn*) instanceP, endpoint, kind, direction, info);
}

static int modbusInstChannelDel(void* instanceP, const char* endpoint)
{
  return connChannelDel((ModbusConn*) instanceP, endpoint);
}

static int modbusInstPublish(void* instanceP, const char* endpoint, const char* json)
{
  return connPublish((ModbusConn*) instanceP, endpoint, json);
}
#endif



// -----------------------------------------------------------------------------
//
// modbusVersionInfo -
//
static const char* modbusVersionInfo(void)
{
  return "modbus 0.1.0 (Modbus TCP, built in - no library)";
}



// -----------------------------------------------------------------------------
//
// bridgeRegister - the one symbol the broker looks for
//
void bridgeRegister(BridgeDriver* driverP)
{
  if (driverP->abiVersion < 1)
    driverP->abiVersion = 1;                         // a host from before the handshake

  driverP->alias       = "modbus";
  driverP->version     = "0.1.0";
  driverP->args        = NULL;
  driverP->init        = modbusInit;
  driverP->close       = modbusClose;
  driverP->channelAdd  = modbusChannelAdd;

  //
  // ABI 9 - only where the HOST has the slot: it allocated this struct at its own size
  //
  if (driverP->abiVersion >= 9)
    driverP->channelAddInfo = modbusChannelAddInfo;
  driverP->channelDel  = modbusChannelDel;
  driverP->publish     = modbusPublish;
  driverP->versionInfo = modbusVersionInfo;

#if BRIDGE_ABI_VERSION >= 17
  //
  // ABI 17: Bridges over the broker's API, each a device of its own
  //
  if (driverP->abiVersion >= 17)
  {
    driverP->bridgeAdd      = modbusBridgeAdd;
    driverP->bridgeUpdate   = modbusBridgeUpdate;
    driverP->bridgeDel      = modbusBridgeDel;
    driverP->instChannelAdd = modbusInstChannelAdd;
    driverP->instChannelDel = modbusInstChannelDel;
    driverP->instPublish    = modbusInstPublish;
  }
#endif

  driverP->abiVersion  = BRIDGE_ABI_VERSION;
}
