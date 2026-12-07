#ifndef __COM_DEBUG_H__
#define __COM_DEBUG_H__

#include "usart.h"
#include "stdio.h"
#include "stdarg.h"
#include <string.h>

//设计日志输出开关
#define DEBUG_LOG_ENABLE 1

#ifdef DEBUG_LOG_ENABLE

//使用宏定义方式只打印文件名称不打印路径名称
#define __FILENAME__ (strrchr(__FILE__, '/') ? strrchr(__FILE__, '/') + 1 : __FILE__)

//使用宏定义方式实现打印日志之前先添加文件名和行号
#define debug_printf( format,...) printf( "[%s:%d]" format, __FILENAME__, __LINE__, ##__VA_ARGS__)

#else
//如果没有开启日志输出，则定义为空
#define debug_printf( format,...)

#endif
#endif
