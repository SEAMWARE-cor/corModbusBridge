//
// FILE            modbusRegisterTest.c
//
// Copyright 2026 Seamware
// SPDX-License-Identifier: Apache-2.0
//
// The plugin driven as the broker does it, against fakeDevice. The PDUs expected are the Modbus Application Protocol's (§ 6);
// the register values are IEEE 754 and two's complement, worked out by hand
//
#include <limits.h>                                   // INT_MAX
#include <stdio.h>                                    // snprintf
#include <string.h>                                   // strstr, memset
#include <time.h>                                     // clock_gettime

#include "mocks.h"                                    // *Mock
#include "fakeDevice.h"                               // driver, driverStart, device*

extern void bridgeRegister(BridgeDriver* driverP);

#define CONFIG     "{ \"modbus\": { \"server\": { \"host\": \"127.0.0.1\", \"port\": 1502, \"unit\": 7, \"pollMs\": 5, \"timeoutMs\": 100 } } }"
#define KV(k, v)   "{\"key\":\"" k "\",\"value\":\"" v "\"}"



// -----------------------------------------------------------------------------
//
// Failures of the system: the n:th call fails, the others do not
//
static int failAt = 0;                                // 1: the next one

static void* mallocFails(size_t size)
{
  return (--failAt == 0) ? NULL : __real_malloc(size);
}

static void* callocFails(size_t n, size_t size)
{
  return (--failAt == 0) ? NULL : __real_calloc(n, size);
}

static char* strdupFails(const char* s)
{
  return (--failAt == 0) ? NULL : __real_strdup(s);
}

static size_t halfRead(void* buf, size_t size, size_t n, FILE* fP)
{
  (void) buf;
  (void) size;
  (void) fP;
  return n / 2;
}

static int noThread(pthread_t* tidP, const pthread_attr_t* attrP, void* (*func)(void*), void* arg)
{
  (void) tidP;
  (void) attrP;
  (void) func;
  (void) arg;
  return 11;                                          // EAGAIN
}

static long long msNow(void)
{
  struct timespec ts;

  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

static int occurrences(const char* text, const char* what)
{
  int n = 0;

  for (const char* p = strstr(text, what); p != NULL; p = strstr(p + 1, what))
    n++;
  return n;
}



COR_TEST(registerFillsWhatTheBrokerHas)
{
  BridgeDriver old = { 0 };

  bridgeRegister(&old);                               // a broker from before the handshake
  COR_CHECK_STR(old.alias, "modbus");
  COR_CHECK_INT(old.abiVersion, BRIDGE_ABI_VERSION);
  COR_CHECK(old.channelAdd != NULL);
  COR_CHECK(old.channelAddInfo == NULL);
  COR_CHECK(old.bridgeAdd == NULL);
  COR_CHECK_STR(old.versionInfo(), "modbus 0.1.0 (Modbus TCP, built in - no library)");

  BridgeDriver nine = { .abiVersion = 9 };
  bridgeRegister(&nine);
  COR_CHECK(nine.channelAddInfo != NULL);
  COR_CHECK(nine.bridgeAdd == NULL);

  BridgeDriver current = { .abiVersion = BRIDGE_ABI_VERSION };
  bridgeRegister(&current);
  COR_CHECK(current.bridgeAdd != NULL);
}



// -----------------------------------------------------------------------------
//
// Values in
//
COR_TEST(whatRegistersBecome)
{
  static const struct { const char* endpoint; const char* info; uint16_t regs[4]; const char* json; } pointV[] =
  {
    { "holding/100", NULL,                                                      { 65535 },                          "65535"             },
    { "holding/110", "[" KV("type", "int16") "]",                               { 0x8000 },                         "-32768"            },
    { "holding/120", "[" KV("type", "uint16") "," KV("scale", "0.1") "," KV("offset", "-40") "]", { 615 },          "21.5"              },
    { "holding/130", "[" KV("type", "int32") "]",                               { 0xFFFF, 0xFFFE },                 "-2"                },
    { "holding/140", "[" KV("type", "uint32") "]",                              { 0xFFFF, 0xFFFE },                 "4294967294"        },
    { "holding/150", "[" KV("type", "uint32") "," KV("order", "CDAB") "]",      { 0x0304, 0x0102 },                 "16909060"          },   // 0x01020304
    { "holding/160", "[" KV("type", "uint32") "," KV("order", "BADC") "]",      { 0x0201, 0x0403 },                 "16909060"          },
    { "holding/170", "[" KV("type", "uint32") "," KV("order", "DCBA") "]",      { 0x0403, 0x0201 },                 "16909060"          },
    { "holding/180", "[" KV("type", "float32") "]",                             { 0x41AC, 0x0000 },                 "21.5"              },
    { "holding/190", "[" KV("type", "float32") "," KV("order", "CDAB") "]",     { 0x0000, 0xC1AC },                 "-21.5"             },
    { "holding/200", "[" KV("type", "float64") "]",                             { 0x4009, 0x21FB, 0x5444, 0x2D18 }, "3.14159265358979"  },
    { "holding/210", "[" KV("type", "float64") "," KV("order", "CDAB") "]",     { 0x2D18, 0x5444, 0x21FB, 0x4009 }, "3.14159265358979"  },
    { "holding/220", "[" KV("type", "float64") "," KV("order", "BADC") "]",     { 0x0940, 0xFB21, 0x4454, 0x182D }, "3.14159265358979"  },
    { "holding/230", "[" KV("type", "float64") "," KV("order", "DCBA") "]",     { 0x182D, 0x4454, 0xFB21, 0x0940 }, "3.14159265358979"  }
  };
  enum { points = sizeof(pointV) / sizeof(pointV[0]) };

  deviceStart();
  for (int ix = 0; ix < points; ix++)
    memcpy(&deviceHolding[100 + ix * 10], pointV[ix].regs, sizeof(pointV[ix].regs));

  COR_CHECK_INT(driverStart(CONFIG), BRIDGE_OK);
  for (int ix = 0; ix < points; ix++)
    COR_CHECK_INT(driver.channelAddInfo(pointV[ix].endpoint, BridgeChannelTopic, BridgeDirectionIn, pointV[ix].info), BRIDGE_OK);

  for (int ix = 0; ix < points; ix++)
  {
    char expected[128];

    snprintf(expected, sizeof(expected), "sampleIn modbus %s %s ", pointV[ix].endpoint, pointV[ix].json);
    if (testBrokerAwait(expected, 2000) == false)
      COR_CHECK_STR(testBrokerSaid(), expected);
  }

  deviceAwaitRequests(2 * points);                    // read again, and not said again: nothing has changed
  COR_CHECK_INT(occurrences(testBrokerSaid(), "sampleIn"), points);
  COR_CHECK_INT(deviceConnects(), 1);
  driver.close();
}



COR_TEST(theFourTablesAndTheirAddresses)
{
  static const char* endpointV[] =
  {
    "coil/5", "discrete/6", "discrete/10007", "input/8", "input/30010", "input/300011", "holding/12", "holding/40014", "holding/400015", "unit/0/holding/16",
    "holding/65535", "holding/465536"
  };
  static const char* expectedV[] =
  {
    "coil/5 true", "discrete/6 true", "discrete/10007 true", "input/8 108", "input/30010 109", "input/300011 110", "holding/12 212", "holding/40014 213",
    "holding/400015 214", "unit/0/holding/16 216", "holding/65535 9", "holding/465536 9"
  };

  deviceStart();
  deviceCoil[5]        = true;
  deviceDiscrete[6]    = true;
  deviceHolding[65535] = 9;
  for (int ix = 0; ix < 30; ix++)
  {
    deviceInput[ix]   = 100 + ix;
    deviceHolding[ix] = 200 + ix;
  }

  driverStart(CONFIG);
  for (unsigned int ix = 0; ix < sizeof(endpointV) / sizeof(endpointV[0]); ix++)
  {
    char expected[128];

    COR_CHECK_INT(driver.channelAdd(endpointV[ix], BridgeChannelTopic, BridgeDirectionBoth), BRIDGE_OK);
    snprintf(expected, sizeof(expected), "sampleIn modbus %s ", expectedV[ix]);
    if (testBrokerAwait(expected, 2000) == false)
      COR_CHECK_STR(testBrokerSaid(), expected);
  }
  driver.close();
}



COR_TEST(aValueIsSaidWhenItChanges)
{
  deviceStart();
  deviceHolding[1] = 10;
  driverStart(CONFIG);
  driver.channelAdd("holding/1", BridgeChannelTopic, BridgeDirectionIn);
  driver.channelAddInfo("holding/40002", BridgeChannelTopic, BridgeDirectionIn, "[" KV("deadband", "2") "]");
  COR_CHECK(testBrokerAwait("holding/1 10 ", 2000));
  COR_CHECK(testBrokerAwait("holding/40002 10 ", 2000));

  deviceHolding[1] = 12;                              // a change of 2: not larger than the deadband
  COR_CHECK(testBrokerAwait("holding/1 12 ", 2000));
  deviceAwaitRequests(4);
  COR_CHECK(strstr(testBrokerSaid(), "holding/40002 12 ") == NULL);
  deviceHolding[1] = 13;
  COR_CHECK(testBrokerAwait("holding/40002 13 ", 2000));

  COR_CHECK_INT(driver.channelDel("holding/1"), BRIDGE_OK);
  COR_CHECK_INT(driver.channelDel("holding/1"), BRIDGE_NOT_FOUND);
  deviceHolding[1] = 20;
  COR_CHECK(testBrokerAwait("holding/40002 20 ", 2000));
  COR_CHECK(strstr(testBrokerSaid(), "holding/1 20 ") == NULL);
  driver.close();
}



//
// A sensor that is not connected: many devices say NaN. JSON has no such number, and the value after it is a change
//
COR_TEST(notANumber)
{
  deviceStart();
  deviceHolding[0] = 0x41AC;                          // 21.5
  driverStart(CONFIG);
  driver.channelAddInfo("holding/0", BridgeChannelTopic, BridgeDirectionIn, "[" KV("type", "float32") "," KV("deadband", "0.5") "]");
  COR_CHECK(testBrokerAwait("sampleIn modbus holding/0 21.5 ", 2000));

  deviceHolding[0] = 0x7FC0;                          // NaN
  COR_CHECK(testBrokerAwait("sampleMetaIn modbus holding/0 21.5 {\"modbusStatus\":\"notANumber\"} ", 2000));
  deviceHolding[0] = 0x4248;                          // 50
  COR_CHECK(testBrokerAwait("sampleMetaIn modbus holding/0 50 {\"modbusStatus\":\"ok\"} ", 2000));
  deviceHolding[0] = 0x7F80;                          // infinite
  COR_CHECK(testBrokerAwait("sampleMetaIn modbus holding/0 50 {\"modbusStatus\":\"notANumber\"} ", 2000));
  COR_CHECK(strstr(testBrokerSaid(), "nan") == NULL);
  COR_CHECK(strstr(testBrokerSaid(), "inf") == NULL);
  driver.close();
}



// -----------------------------------------------------------------------------
//
// A device that does not answer as it should: said once, and once more when it does again
//
COR_TEST(aDeviceThatDoesNotAnswerRight)
{
  static const struct { DeviceMode mode; const char* status; } badV[] =
  {
    { DeviceSilent,               "timeout"     },
    { DeviceHeaderOnly,           "timeout"     },
    { DeviceSendFails,            "unreachable" },
    { DeviceWrongTransaction,     "badResponse" },
    { DeviceWrongProtocol,        "badResponse" },
    { DeviceTooShort,             "badResponse" },
    { DeviceTooLong,              "badResponse" },
    { DeviceWrongFunction,        "badResponse" },
    { DeviceWrongByteCount,       "badResponse" },
    { DeviceEmpty,                "badResponse" },
    { DeviceExceptionWithoutCode, "badResponse" }
  };

  deviceStart();
  deviceHolding[3] = 33;
  deviceCoil[3]    = true;
  driverStart(CONFIG);
  driver.channelAdd("holding/3", BridgeChannelTopic, BridgeDirectionIn);
  driver.channelAdd("coil/3", BridgeChannelTopic, BridgeDirectionIn);
  COR_CHECK(testBrokerAwait("sampleIn modbus holding/3 33 ", 2000));
  COR_CHECK(testBrokerAwait("sampleIn modbus coil/3 true ", 2000));

  for (unsigned int ix = 0; ix < sizeof(badV) / sizeof(badV[0]); ix++)
  {
    char expected[128];
    char coil[128];

    testBrokerForget();
    deviceSet(badV[ix].mode);
    snprintf(expected, sizeof(expected), "sampleMetaIn modbus holding/3 33 {\"modbusStatus\":\"%s\"} ", badV[ix].status);
    snprintf(coil,     sizeof(coil),     "sampleMetaIn modbus coil/3 true {\"modbusStatus\":\"%s\"} ", badV[ix].status);
    if ((testBrokerAwait(expected, 2000) == false) || (testBrokerAwait(coil, 2000) == false))
      COR_CHECK_STR(testBrokerSaid(), expected);

    deviceAwaitRequests(6);
    COR_CHECK_INT(occurrences(testBrokerSaid(), "holding/3"), 1);
    deviceSet(DeviceOk);
    COR_CHECK(testBrokerAwait("sampleMetaIn modbus holding/3 33 {\"modbusStatus\":\"ok\"} ", 2000));
    COR_CHECK(testBrokerAwait("sampleMetaIn modbus coil/3 true {\"modbusStatus\":\"ok\"} ", 2000));
  }

  testBrokerForget();
  deviceSet(DeviceSilent);                            // the connection is dropped, and another cannot be had
  COR_CHECK(testBrokerAwait("\"timeout\"", 2000));
  deviceSet(DeviceNotThere);
  COR_CHECK(testBrokerAwait("holding/3 33 {\"modbusStatus\":\"unreachable\"} ", 2000));
  driver.close();
}



//
// Modbus Application Protocol § 7: the exception codes
//
COR_TEST(theExceptions)
{
  static const struct { int code; const char* status; } exceptionV[] =
  {
    { 1, "illegalFunction" }, { 2, "illegalAddress" }, { 3, "illegalValue" }, { 4, "deviceFailure" }, { 5, "acknowledge" }, { 6, "deviceBusy" },
    { 8, "memoryParityError" }, { 10, "gatewayPathUnavailable" }, { 11, "gatewayTargetFailed" }, { 12, "exception" }, { 255, "exception" }
  };

  deviceStart();
  driverStart(CONFIG);
  driver.channelAdd("input/3", BridgeChannelTopic, BridgeDirectionIn);
  COR_CHECK(testBrokerAwait("sampleIn modbus input/3 0 ", 2000));

  for (unsigned int ix = 0; ix < sizeof(exceptionV) / sizeof(exceptionV[0]); ix++)
  {
    char expected[128];

    testBrokerForget();
    deviceException = exceptionV[ix].code;
    deviceSet(DeviceException);
    snprintf(expected, sizeof(expected), "sampleMetaIn modbus input/3 0 {\"modbusStatus\":\"%s\"} ", exceptionV[ix].status);
    if (testBrokerAwait(expected, 2000) == false)
      COR_CHECK_STR(testBrokerSaid(), expected);
    deviceSet(DeviceOk);
    COR_CHECK(testBrokerAwait("{\"modbusStatus\":\"ok\"}", 2000));
  }

  COR_CHECK_INT(deviceConnects(), 1);                 // an answer, if not the one hoped for: the connection is good
  driver.close();
}



//
// Nothing known yet: nothing to say, but in the log. And a broker without sampleMetaIn gets the values alone
//
COR_TEST(aStatusWithoutAValueOrWithoutMeta)
{
  deviceStart();
  deviceSet(DeviceSilent);
  driverStart(CONFIG);
  driver.channelAdd("holding/3", BridgeChannelTopic, BridgeDirectionIn);
  COR_CHECK(deviceAwaitRequests(3));
  COR_CHECK_STR(testBrokerSaid(), "");
  deviceSet(DeviceBytewise);
  COR_CHECK(testBrokerAwait("sampleMetaIn modbus holding/3 0 {\"modbusStatus\":\"ok\"} ", 2000));
  driver.close();

  testBrokerForget();
  testBroker.abiVersion = 5;
  driver.init(NULL, &testBroker);                     // the configuration is still the first one's
  driver.channelAdd("holding/3", BridgeChannelTopic, BridgeDirectionIn);
  COR_CHECK(testBrokerAwait("sampleIn modbus holding/3 0 ", 2000));
  testBrokerForget();
  deviceSet(DeviceSilent);
  deviceAwaitRequests(3);
  COR_CHECK_STR(testBrokerSaid(), "");
  deviceSet(DeviceOk);
  COR_CHECK(testBrokerAwait("sampleIn modbus holding/3 0 ", 2000));
  driver.close();
}



//
// The device closes a connection it has answered on: the next request is made on a new one, and nobody sees it
//
COR_TEST(aConnectionTheDeviceHasClosed)
{
  static const DeviceMode modeV[] = { DeviceClosesIdle, DeviceClosesLate, DeviceBabbles };    // the last: one with bytes nobody asked for is not to be trusted

  deviceStart();
  driverStart(CONFIG);
  driver.channelAdd("holding/3", BridgeChannelTopic, BridgeDirectionBoth);
  COR_CHECK(testBrokerAwait("sampleIn modbus holding/3 0 ", 2000));

  for (int ix = 0; ix < 3; ix++)
  {
    int connects = deviceConnects();

    testBrokerForget();
    deviceSet(modeV[ix]);
    deviceAwaitRequests(4);
    driver.publish("holding/3", (ix == 0) ? "1" : (ix == 1) ? "2" : "3");
    COR_CHECK(deviceAwaitWrites(ix + 1));
    deviceAwaitRequests(4);
    COR_CHECK_STR(testBrokerSaid(), "");              // no status, and register 3 reads 0 whatever is written
    COR_CHECK(deviceConnects() >= connects + 3);
  }

  COR_CHECK_STR(deviceWrites(), "7: 06 00 03 00 01\n7: 06 00 03 00 02\n7: 06 00 03 00 03\n");
  driver.close();
}



// -----------------------------------------------------------------------------
//
// Values out
//
COR_TEST(whatAWriteSends)
{
  static const struct { const char* endpoint; const char* info; const char* json; const char* pdu; } writeV[] =
  {
    { "coil/5",         NULL,                                                       "true",       "7: 05 00 05 ff 00\n"                         },
    { "coil/6",         NULL,                                                       " \t\r\nfalse", "7: 05 00 06 00 00\n"                       },
    { "holding/1",      NULL,                                                       "65535",      "7: 06 00 01 ff ff\n"                         },
    { "unit/9/holding/2", "[" KV("type", "int16") "]",                              "-2",         "9: 06 00 02 ff fe\n"                         },
    { "holding/3",      "[" KV("scale", "0.1") "]",                                 "21.3",       "7: 06 00 03 00 d5\n"                         },   // 213
    { "holding/4",      "[" KV("scale", "0.1") "," KV("offset", "-40") "]",         "21.5",       "7: 06 00 04 02 67\n"                         },   // 615
    { "holding/5",      "[" KV("type", "int16") "," KV("scale", "0.01") "]",        "-1.15",      "7: 06 00 05 ff 8d\n"                         },   // -115
    { "holding/10",     "[" KV("type", "int32") "]",                                "-2",         "7: 10 00 0a 00 02 04 ff ff ff fe\n"          },
    { "holding/12",     "[" KV("type", "uint32") "," KV("order", "CDAB") "]",       "16909060",   "7: 10 00 0c 00 02 04 03 04 01 02\n"          },
    { "holding/14",     "[" KV("type", "uint32") "," KV("order", "BADC") "]",       "16909060",   "7: 10 00 0e 00 02 04 02 01 04 03\n"          },
    { "holding/16",     "[" KV("type", "uint32") "," KV("order", "DCBA") "]",       "16909060",   "7: 10 00 10 00 02 04 04 03 02 01\n"          },
    { "holding/18",     "[" KV("type", "float32") "]",                              "21.5",       "7: 10 00 12 00 02 04 41 ac 00 00\n"          },
    { "holding/20",     "[" KV("type", "float64") "]",                              "-21.5",      "7: 10 00 14 00 04 08 c0 35 80 00 00 00 00 00\n" },
    { "holding/24",     "[" KV("type", "float64") "," KV("order", "CDAB") "]",      "-21.5",      "7: 10 00 18 00 04 08 00 00 00 00 80 00 c0 35\n" },
    { "holding/28",     "[" KV("type", "float64") "," KV("order", "DCBA") "]",      "-21.5",      "7: 10 00 1c 00 04 08 00 00 00 00 00 80 35 c0\n" }
  };
  enum { writes = sizeof(writeV) / sizeof(writeV[0]) };
  char expected[2048] = "";

  deviceStart();
  driverStart(CONFIG);
  for (int ix = 0; ix < writes; ix++)
  {
    COR_CHECK_INT(driver.channelAddInfo(writeV[ix].endpoint, BridgeChannelTopic, BridgeDirectionOut, writeV[ix].info), BRIDGE_OK);
    COR_CHECK_INT(driver.publish(writeV[ix].endpoint, writeV[ix].json), BRIDGE_OK);
    strcat(expected, writeV[ix].pdu);
  }

  COR_CHECK(deviceAwaitWrites(writes));
  COR_CHECK_STR(deviceWrites(), expected);
  COR_CHECK_INT(deviceRequests(), writes);            // Channels out: not polled
  COR_CHECK_STR(testBrokerSaid(), "");

  deviceSet(DeviceException);                         // a refused write is said in the log
  driver.publish("holding/1", "1");
  COR_CHECK(deviceAwaitWrites(writes + 1));
  driver.close();
}



COR_TEST(whatCannotBeWritten)
{
  static const struct { const char* endpoint; const char* info; const char* json; } badV[] =
  {
    { "input/1",    NULL,                                                "1"            },
    { "discrete/1", NULL,                                                "true"         },
    { "coil/1",     NULL,                                                "1"            },    // doc/modbus-bridge.md § 2.4: true or false
    { "coil/2",     NULL,                                                "\"on\""       },
    { "holding/1",  NULL,                                                "true"         },    // ... and for a register, a number
    { "holding/2",  NULL,                                                "\"1\""        },
    { "holding/3",  NULL,                                                "null"         },
    { "holding/4",  NULL,                                                "-1"           },
    { "holding/5",  NULL,                                                "65536"        },
    { "holding/6",  "[" KV("type", "int16") "]",                         "32768"        },
    { "holding/7",  "[" KV("type", "int16") "]",                         "-32769"       },
    { "holding/8",  "[" KV("type", "int32") "]",                         "2147483648"   },
    { "holding/9",  "[" KV("type", "int32") "]",                         "-2147483649"  },
    { "holding/10", "[" KV("type", "uint32") "]",                        "4294967296"   },
    { "holding/11", "[" KV("type", "uint32") "]",                        "-1"           },
    { "holding/12", "[" KV("type", "float32") "]",                       "1e300"        },
    { "holding/13", "[" KV("type", "float64") "," KV("scale", "1e-300") "]", "1e300"    }
  };

  deviceStart();
  driverStart(CONFIG);
  for (unsigned int ix = 0; ix < sizeof(badV) / sizeof(badV[0]); ix++)
  {
    COR_CHECK_INT(driver.channelAddInfo(badV[ix].endpoint, BridgeChannelTopic, BridgeDirectionOut, badV[ix].info), BRIDGE_OK);
    if (COR_CHECK_INT(driver.publish(badV[ix].endpoint, badV[ix].json), BRIDGE_BAD_INPUT) == false)
      COR_CHECK_STR(badV[ix].endpoint, badV[ix].json);
  }
  COR_CHECK_INT(driver.publish("holding/99", "1"), BRIDGE_NOT_FOUND);

  callocMock = callocFails;
  failAt     = 1;
  COR_CHECK_INT(driver.publish("holding/1", "1"), BRIDGE_ERR);
  callocMock = NULL;
  strdupMock = strdupFails;
  failAt     = 1;
  COR_CHECK_INT(driver.publish("holding/1", "1"), BRIDGE_ERR);
  strdupMock = NULL;

  driver.close();
  COR_CHECK_STR(deviceWrites(), "");
}



// -----------------------------------------------------------------------------
//
// Channels
//
COR_TEST(aChannelThatIsRefused)
{
  static const char* endpointV[] =
  {
    "", "holding", "holding/", "holding/x", "holding/1x", "holding/-1", "holding/+1", "holding/ 1", "holding/1?type=int16", "register/1", "coils/1", "holding/65536",
    "holding/465537", "unit/1", "unit/x/holding/1", "unit//holding/1", "unit/256/holding/1", "unit/-1/holding/1", "unit/1x/holding/1", "/1"
  };
  static const char* infoV[] =
  {
    "{}", "not json", "[{\"key\":\"type\"}]", "[{\"key\":1,\"value\":\"2\"}]", "[" KV("scaling", "2") "]", "[" KV("type", "int8") "]", "[" KV("type", "bool") "]",
    "[" KV("order", "ABDC") "]", "[" KV("order", "AB") "]",
    "[" KV("scale", "0") "]", "[" KV("scale", "x") "]", "[" KV("scale", "2x") "]", "[" KV("scale", "") "]", "[" KV("scale", "nan") "]", "[" KV("scale", "inf") "]",
    "[" KV("offset", "x") "]", "[" KV("offset", "1,5") "]", "[" KV("deadband", "-1") "]", "[" KV("deadband", "much") "]",
    "[" KV("poll", "x") "]", "[" KV("poll", "-1") "]", "[" KV("poll", "1s") "]", "[" KV("poll", "4294967297") "]"
  };
  char longOne[600];

  deviceStart();
  driverStart(CONFIG);

  COR_CHECK_INT(driver.channelAdd("holding/1", BridgeChannelService, BridgeDirectionIn), BRIDGE_UNSUPPORTED);

  for (unsigned int ix = 0; ix < sizeof(endpointV) / sizeof(endpointV[0]); ix++)
  {
    if (COR_CHECK_INT(driver.channelAdd(endpointV[ix], BridgeChannelTopic, BridgeDirectionOut), BRIDGE_BAD_INPUT) == false)
      COR_CHECK_STR(endpointV[ix], "refused");
  }

  memset(longOne, '0', sizeof(longOne));              // holding/000...01: an address, and longer than a sample can say it back
  memcpy(longOne, "holding/", 8);
  strcpy(&longOne[sizeof(longOne) - 2], "1");
  COR_CHECK_INT(driver.channelAdd(longOne, BridgeChannelTopic, BridgeDirectionOut), BRIDGE_BAD_INPUT);

  for (unsigned int ix = 0; ix < sizeof(infoV) / sizeof(infoV[0]); ix++)
  {
    if (COR_CHECK_INT(driver.channelAddInfo("holding/1", BridgeChannelTopic, BridgeDirectionOut, infoV[ix]), BRIDGE_BAD_INPUT) == false)
      COR_CHECK_STR(infoV[ix], "refused");
  }
  COR_CHECK_INT(driver.channelAddInfo("coil/1", BridgeChannelTopic, BridgeDirectionOut, "[" KV("type", "uint16") "]"), BRIDGE_BAD_INPUT);
  COR_CHECK_INT(driver.channelAddInfo("coil/1", BridgeChannelTopic, BridgeDirectionOut, "[" KV("type", "bool") "]"), BRIDGE_OK);
  COR_CHECK_INT(driver.channelAddInfo("holding/65535", BridgeChannelTopic, BridgeDirectionOut, "[" KV("type", "int32") "]"), BRIDGE_BAD_INPUT);

  //
  // No memory is not a Channel that is wrong
  //
  strdupMock = strdupFails;
  failAt     = 1;
  COR_CHECK_INT(driver.channelAddInfo("holding/1", BridgeChannelTopic, BridgeDirectionOut, "[]"), BRIDGE_ERR);
  failAt     = 1;
  COR_CHECK_INT(driver.channelAdd("holding/1", BridgeChannelTopic, BridgeDirectionOut), BRIDGE_ERR);
  strdupMock = NULL;

  COR_CHECK_INT(driver.publish("holding/1", "1"), BRIDGE_NOT_FOUND);
  driver.close();
}



COR_TEST(asManyAsThereIsRoomFor)
{
  char endpoint[32];

  deviceStart();
  driverStart(CONFIG);
  for (int ix = 0; ix < 512; ix++)
  {
    snprintf(endpoint, sizeof(endpoint), "holding/%d", ix);
    COR_CHECK_INT(driver.channelAdd(endpoint, BridgeChannelTopic, BridgeDirectionOut), BRIDGE_OK);
  }

  COR_CHECK_INT(driver.channelAdd("holding/512", BridgeChannelTopic, BridgeDirectionOut), BRIDGE_ERR);
  COR_CHECK_INT(driver.channelAdd("holding/7", BridgeChannelTopic, BridgeDirectionOut), BRIDGE_OK);      // it is there already
  COR_CHECK_INT(driver.channelDel("holding/100"), BRIDGE_OK);
  COR_CHECK_INT(driver.channelAdd("holding/512", BridgeChannelTopic, BridgeDirectionOut), BRIDGE_OK);
  driver.close();
}



//
// A Channel deleted, and one of another meaning made in its place, while its poll is on the way: the answer is nobody's
//
static int  slowPolls = 0;

static ssize_t recvDuringWhichTheChannelGoes(int fd, void* buf, size_t n, int flags)
{
  if (((flags & MSG_PEEK) == 0) && (n == 7) && (slowPolls++ == 0))
  {
    driver.channelDel("holding/3");
    driver.channelAddInfo("holding/3", BridgeChannelTopic, BridgeDirectionIn, "[" KV("scale", "2") "]");
  }

  (void) fd;
  static uint8_t answer[11];                          // the header and one register, 0x0021
  static int     ix = 0;

  if (flags & MSG_PEEK)
    return __real_recv(-1, buf, n, flags) * 0;        // closed after each: every request has transaction n on a new connection
  if (n == 7)
  {
    uint8_t frame[11] = { 0, slowPolls, 0, 0, 0, 5, 7, 3, 2, 0, 0x21 };
    memcpy(answer, frame, sizeof(answer));
    ix = 0;
  }
  memcpy(buf, &answer[ix], n);
  ix += n;
  return n;
}

COR_TEST(aChannelReplacedDuringItsPoll)
{
  deviceStart();
  recvMock = recvDuringWhichTheChannelGoes;
  driverStart(CONFIG);
  driver.channelAdd("holding/3", BridgeChannelTopic, BridgeDirectionIn);
  COR_CHECK(testBrokerAwait("sampleIn modbus holding/3 66 ", 2000));
  COR_CHECK(strstr(testBrokerSaid(), "holding/3 33 ") == NULL);
  driver.close();
}



// -----------------------------------------------------------------------------
//
// The connection
//
static int noAddress(const char* host, const char* port, const struct addrinfo* hintsP, struct addrinfo** resPP)
{
  (void) host;
  (void) port;
  (void) hintsP;
  (void) resPP;
  return -2;                                          // EAI_NONAME
}

static int noSocket(int domain, int type, int protocol)
{
  (void) domain;
  (void) type;
  (void) protocol;
  return -1;
}

COR_TEST(noNameAndNoSocket)
{
  deviceStart();
  driverStart(CONFIG);
  driver.channelAdd("holding/3", BridgeChannelTopic, BridgeDirectionIn);
  COR_CHECK(testBrokerAwait("sampleIn modbus holding/3 0 ", 2000));

  getaddrinfoMock = noAddress;
  deviceSet(DeviceSilent);
  COR_CHECK(testBrokerAwait("{\"modbusStatus\":\"unreachable\"}", 2000));
  getaddrinfoMock = NULL;
  deviceSet(DeviceOk);
  COR_CHECK(testBrokerAwait("{\"modbusStatus\":\"ok\"}", 2000));

  testBrokerForget();
  socketMock = noSocket;
  deviceSet(DeviceSilent);
  COR_CHECK(testBrokerAwait("{\"modbusStatus\":\"unreachable\"}", 2000));
  socketMock = NULL;
  driver.close();
}



//
// A device that takes the timeout for each request, 200 Channels and 200 writes: the broker's end waits for the one on its way
//
static int slowConnect(int fd, const struct sockaddr* addrP, socklen_t len)
{
  struct timespec ts = { 0, 50 * 1000000 };

  (void) fd;
  (void) addrP;
  (void) len;
  __atomic_add_fetch(&slowPolls, 1, __ATOMIC_RELEASE);
  nanosleep(&ts, NULL);
  return -1;
}

COR_TEST(closeDoesNotWaitForEveryChannel)
{
  char endpoint[32];

  connectMock = slowConnect;

  for (int out = 0; out < 2; out++)
  {
    driverStart("{ \"modbus\": { \"server\": { \"host\": \"127.0.0.1\" } } }");
    for (int ix = 0; ix < 200; ix++)
    {
      snprintf(endpoint, sizeof(endpoint), "holding/%d", ix);
      driver.channelAdd(endpoint, BridgeChannelTopic, (out == 1) ? BridgeDirectionOut : BridgeDirectionIn);
      if (out == 1)
        driver.publish(endpoint, "1");
    }

    int before = __atomic_load_n(&slowPolls, __ATOMIC_ACQUIRE);
    for (int ix = 0; (ix < 2000) && (__atomic_load_n(&slowPolls, __ATOMIC_ACQUIRE) == before); ix++)
      nanosleep(&(struct timespec) { 0, 1000000 }, NULL);

    long long start = msNow();
    driver.close();
    COR_CHECK(msNow() - start < 2000);                // all of them: 10 s
  }
}



// -----------------------------------------------------------------------------
//
// The configuration file
//
static char connectedTo[256];

static int whereTo(const char* host, const char* port, const struct addrinfo* hintsP, struct addrinfo** resPP)
{
  (void) hintsP;
  (void) resPP;
  snprintf(connectedTo, sizeof(connectedTo), "%s:%s", host, port);
  __atomic_add_fetch(&slowPolls, 1, __ATOMIC_RELEASE);
  return -2;
}

static const char* serverOf(const char* config)       // where a Bridge with this file connects to
{
  getaddrinfoMock = whereTo;
  slowPolls       = 0;
  COR_CHECK_INT(driverStart(config), BRIDGE_OK);
  driver.channelAddInfo("holding/1", BridgeChannelTopic, BridgeDirectionIn, "[" KV("poll", "5") "]");
  for (int ix = 0; (ix < 2000) && (__atomic_load_n(&slowPolls, __ATOMIC_ACQUIRE) == 0); ix++)
    nanosleep(&(struct timespec) { 0, 1000000 }, NULL);
  driver.close();
  return connectedTo;
}

COR_TEST(theFilesServer)
{
  COR_CHECK_STR(serverOf(NULL), "127.0.0.1:502");     // the defaults
  COR_CHECK_STR(serverOf("not json"), "127.0.0.1:502");
  COR_CHECK_STR(serverOf("{}"), "127.0.0.1:502");
  COR_CHECK_STR(serverOf("{ \"modbus\": {} }"), "127.0.0.1:502");
  COR_CHECK_STR(serverOf("{ \"modbus\": { \"server\": 1 } }"), "127.0.0.1:502");

  freadMock = halfRead;
  COR_CHECK_STR(serverOf("{ \"modbus\": { \"server\": { \"host\": \"plc\" } } }"), "127.0.0.1:502");
  freadMock = NULL;
  driver.init("/no/such/file", &testBroker);
  driver.close();
  mallocMock = mallocFails;
  failAt     = 1;
  driver.init("/dev/null", &testBroker);
  mallocMock = NULL;
  driver.close();

  //
  // What does not fit is left out, the rest taken
  //
  COR_CHECK_STR(serverOf("{ \"modbus\": { \"server\": { \"host\": 7, \"port\": 1502, \"unit\": 256, \"pollMs\": 0, \"timeoutMs\": \"x\", \"x\": 1 } } }"), "127.0.0.1:1502");
  COR_CHECK_STR(serverOf("{ \"modbus\": { \"server\": { \"host\": \"plc\", \"port\": 65536 } } }"), "plc:1502");
  COR_CHECK_STR(serverOf("{ \"modbus\": { \"server\": { \"host\": \"\" } } }"), "plc:1502");

  pthread_createMock = noThread;
  COR_CHECK_INT(driverStart(NULL), BRIDGE_ERR);
  driver.close();
}



// -----------------------------------------------------------------------------
//
// Bridges over the broker's API
//
COR_TEST(aBridgeOverTheApi)
{
  void* m2P = NULL;
  char  why[256];

  deviceStart();
  deviceHolding[1] = 11;
  driverStart(CONFIG);
  driver.channelAdd("holding/1", BridgeChannelTopic, BridgeDirectionIn);

  COR_CHECK_INT(driver.bridgeAdd("m2", "{ \"server\": { \"host\": \"127.0.0.1\", \"unit\": 0, \"pollMs\": 5 } }", &m2P, why, sizeof(why)), BRIDGE_OK);
  COR_CHECK_INT(driver.instChannelAdd(m2P, "holding/1", BridgeChannelTypeChannel, BridgeChannelTopic, BridgeDirectionBoth, "[" KV("scale", "2") "]"), BRIDGE_OK);
  COR_CHECK(testBrokerAwait("sampleIn modbus holding/1 11 ", 2000));
  COR_CHECK(testBrokerAwait("sampleIn m2 holding/1 22 ", 2000));
  COR_CHECK_INT(driver.instPublish(m2P, "holding/1", "44"), BRIDGE_OK);
  COR_CHECK(deviceAwaitWrites(1));
  COR_CHECK_STR(deviceWrites(), "0: 06 00 01 00 16\n");

  //
  // An update that is refused, or gets no thread, leaves the Bridge as it was, Channels included (BridgeDriver.h)
  //
  COR_CHECK_INT(driver.bridgeUpdate(m2P, "{}", why, sizeof(why)), BRIDGE_BAD_INPUT);
  pthread_createMock = noThread;
  COR_CHECK_INT(driver.bridgeUpdate(m2P, "{ \"server\": { \"host\": \"127.0.0.1\", \"unit\": 9 } }", why, sizeof(why)), BRIDGE_ERR);
  COR_CHECK_STR(why, "cannot start the I/O thread");
  pthread_createMock = NULL;
  COR_CHECK_INT(driver.instPublish(m2P, "holding/1", "46"), BRIDGE_OK);
  COR_CHECK(deviceAwaitWrites(2));
  COR_CHECK_STR(deviceWrites(), "0: 06 00 01 00 16\n0: 06 00 01 00 17\n");

  COR_CHECK_INT(driver.bridgeUpdate(m2P, "{ \"server\": { \"host\": \"127.0.0.1\", \"unit\": 9 } }", why, sizeof(why)), BRIDGE_OK);
  COR_CHECK_INT(driver.instChannelDel(m2P, "holding/1"), BRIDGE_NOT_FOUND);     // the broker hands them over again
  driver.instChannelAdd(m2P, "holding/2", BridgeChannelTypeChannel, BridgeChannelTopic, BridgeDirectionOut, NULL);
  driver.instPublish(m2P, "holding/2", "1");
  COR_CHECK(deviceAwaitWrites(3));
  COR_CHECK_STR(deviceWrites(), "0: 06 00 01 00 16\n0: 06 00 01 00 17\n9: 06 00 02 00 01\n");

  driver.bridgeDel(m2P);
  driver.close();
}



COR_TEST(aBridgeOverTheApiThatIsRefused)
{
  static const struct { const char* options; const char* why; } badV[] =
  {
    { "{}",                                                     "bridgeOptions.server is missing - { \"server\": { \"host\": \"10.0.0.5\", \"port\": 502 } }" },
    { "[]",                                                     "bridgeOptions.server is missing - { \"server\": { \"host\": \"10.0.0.5\", \"port\": 502 } }" },
    { "{ \"server\": 1 }",                                      "bridgeOptions.server is missing - { \"server\": { \"host\": \"10.0.0.5\", \"port\": 502 } }" },
    { "{ \"server\": {} }",                                     "server.host is mandatory - the device's name or address" },
    { "{ \"server\": { \"host\": 1 } }",                        "server.host: a host name or address" },
    { "{ \"server\": { \"host\": \"a\", \"port\": 0 } }",       "server.port: an integer 1-65535" },
    { "{ \"server\": { \"host\": \"a\", \"unit\": -1 } }",      "server.unit: an integer 0-255" },
    { "{ \"server\": { \"host\": \"a\", \"pollMs\": 1.5 } }",   "server.pollMs: an integer of milliseconds, 1 or more" },
    { "{ \"server\": { \"host\": \"a\", \"baud\": 9600 } }",    "server.baud: not a member (host, port, unit, pollMs, timeoutMs)" },
    { "{ \"server\": { \"host\": \"a\" }, \"x\": 1 }",          "'x' is not a member of a modbus Bridge's bridgeOptions (server)" }
  };
  void* m2P = NULL;
  char  why[256];

  driverStart(NULL);
  for (unsigned int ix = 0; ix < sizeof(badV) / sizeof(badV[0]); ix++)
  {
    COR_CHECK_INT(driver.bridgeAdd("m2", badV[ix].options, &m2P, why, sizeof(why)), BRIDGE_BAD_INPUT);
    COR_CHECK_STR(why, badV[ix].why);
  }

  strdupMock = strdupFails;
  failAt     = 1;
  COR_CHECK_INT(driver.bridgeAdd("m2", "{ \"server\": { \"host\": \"a\" } }", &m2P, why, sizeof(why)), BRIDGE_BAD_INPUT);
  COR_CHECK_STR(why, "out of memory");
  why[0] = 0;
  failAt = 2;                                         // the options, the alias
  COR_CHECK_INT(driver.bridgeAdd("m2", "{ \"server\": { \"host\": \"a\" } }", &m2P, why, sizeof(why)), BRIDGE_ERR);
  COR_CHECK_STR(why, "out of memory");
  strdupMock = NULL;

  callocMock = callocFails;
  failAt     = 1;
  COR_CHECK_INT(driver.bridgeAdd("m2", "{ \"server\": { \"host\": \"a\" } }", &m2P, why, sizeof(why)), BRIDGE_ERR);
  callocMock = NULL;
  pthread_createMock = noThread;
  COR_CHECK_INT(driver.bridgeAdd("m2", "{ \"server\": { \"host\": \"a\" } }", &m2P, why, sizeof(why)), BRIDGE_ERR);
  COR_CHECK_STR(why, "cannot start the I/O thread");
  pthread_createMock = NULL;
  COR_CHECK(m2P == NULL);
  driver.close();
}
