#ifndef SAFETY_CMD_H
#define SAFETY_CMD_H

/*
 * cmd.h —— 命令行接口（成员1 实现，cmd.c；在 main 主线程中运行）
 *
 * 支持命令（需求 FR-07）：
 *   ? | help              显示所有命令及参数格式
 *   info                  查看各传感器、报警、风扇、蜂鸣器、状态灯当前值
 *   uppath <坐标文件名>    读取程序目录下的历史路径文本，按协议 0x0200 序列上传
 *   quit | exit           退出程序
 */

#include "common.h"

int  cmd_init(void);           /* 启动 uppath 上传线程 */
void cmd_shutdown(void);       /* 停止上传线程 */
void cmd_loop(void);           /* 主线程命令循环 */
int  cmd_handle_line(char *line);  /* 执行一行命令 */
int  cmd_is_uploading(void);   /* 1=uppath 回放中，app 线程暂停周期上报以免打断历史轨迹 */

#endif /* SAFETY_CMD_H */
