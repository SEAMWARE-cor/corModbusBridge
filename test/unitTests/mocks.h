#ifndef TEST_MOCKS_H_
#define TEST_MOCKS_H_

//
// FILE            mocks.h
//
// Copyright 2026 Seamware
// SPDX-License-Identifier: Apache-2.0
//
// The functions of the system that a unit test can replace (corBase corUnitTest.h, COR_MOCK) - one line each, the makefile reads them
//
#include <netdb.h>                                    // struct addrinfo
#include <pthread.h>                                  // pthread_t
#include <stdio.h>                                    // FILE
#include <stdlib.h>                                   // size_t
#include <sys/socket.h>                               // struct sockaddr, socklen_t
#include <sys/types.h>                                // ssize_t

#include "corBase/corUnitTest.h"                      // COR_MOCK

COR_MOCK(void*, malloc, (size_t size), (size))
COR_MOCK(void*, calloc, (size_t n, size_t size), (n, size))
COR_MOCK(char*, strdup, (const char* s), (s))
COR_MOCK(size_t, fread, (void* buf, size_t size, size_t n, FILE* fP), (buf, size, n, fP))
COR_MOCK(int, pthread_create, (pthread_t* tidP, const pthread_attr_t* attrP, void* (*func)(void*), void* arg), (tidP, attrP, func, arg))
COR_MOCK(int, getaddrinfo, (const char* host, const char* port, const struct addrinfo* hintsP, struct addrinfo** resPP), (host, port, hintsP, resPP))
COR_MOCK(int, socket, (int domain, int type, int protocol), (domain, type, protocol))
COR_MOCK(int, connect, (int fd, const struct sockaddr* addrP, socklen_t len), (fd, addrP, len))
COR_MOCK(ssize_t, send, (int fd, const void* buf, size_t n, int flags), (fd, buf, n, flags))
COR_MOCK(ssize_t, recv, (int fd, void* buf, size_t n, int flags), (fd, buf, n, flags))

#endif  // TEST_MOCKS_H_
