#pragma once
#include <stddef.h>
#include <stdarg.h>
#define stdout 1
#define stderr 2
extern "C" int __attribute__((import_module("env"), import_name("puts"))) puts(const char*);
extern "C" void __attribute__((import_module("env"), import_name("fail"))) fail(int,unsigned,const char*);
inline void fprintf(int,const char*,int l,unsigned t,const char*s){fail(l,t,s);}
inline int fputs(const char*,int){return 0;}
inline int putchar(int){return 0;}
inline int vprintf(const char*,va_list){return 0;}
inline int printf(const char*,...){return 0;}
inline int snprintf(char*out,size_t max,const char*,const char*a,const char*b=""){
 size_t i=0;while(*a && i+1<max)out[i++]=*a++;while(*b && i+1<max)out[i++]=*b++;out[i]=0;return i;}
