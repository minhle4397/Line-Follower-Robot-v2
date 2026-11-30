/**
 * @file    app.h
 * @brief   Line follower application. The only entry points used by main.c.
 */
#ifndef APP_H
#define APP_H

void App_Init(void); /* call once after the CubeMX MX_xxx_Init() calls */
void App_Run(void);  /* call in the main while(1) loop                 */

#endif /* APP_H */
