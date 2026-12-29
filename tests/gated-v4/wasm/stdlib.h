#pragma once
extern "C" [[noreturn]] void __attribute__((import_module("env"), import_name("exit"))) exit(int);
