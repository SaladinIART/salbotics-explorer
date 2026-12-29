// Marks a function that Python calls: Windows and the other systems spell it differently.
#pragma once
#ifdef _WIN32
#define SIL_API extern "C" __declspec(dllexport)
#else
#define SIL_API extern "C" __attribute__((visibility("default")))
#endif
