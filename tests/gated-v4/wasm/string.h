#pragma once
#include <stddef.h>
extern "C" int strcmp(const char*a,const char*b){while(*a && *a==*b){a++;b++;}return *a-*b;}
extern "C" void* memcpy(void *d,const void*s,size_t n){for(size_t i=0;i<n;i++)((volatile char*)d)[i]=((const char*)s)[i];return d;}
extern "C" void* memset(void *d,int v,size_t n){for(size_t i=0;i<n;i++)((volatile char*)d)[i]=v;return d;}
