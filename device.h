#ifndef __DEVICE_H__
#define __DEVICE_H__

/* =====================================================================
 *  硬件设备封装接口
 *  目标板：FS6818 (S5P6818, ARM Linux)，设备驱动见 sources/ 与 Arduino_driver/
 * ===================================================================== */

/* ---- RGB 状态指示灯 ---- */
int  led_open(void);
void led_close(void);
/* color: 'r' / 'g' / 'b'；on: 1=亮 0=灭 */
void led_set(char color, int on);

/* ---- 蜂鸣器 ---- */
int  buzzer_open(void);
void buzzer_close(void);
void buzzer_on(void);
void buzzer_off(void);

/* ---- 风扇(直流电机) ---- */
int  fan_open(void);
void fan_close(void);
void fan_on(void);
void fan_off(void);

/* ---- LM75 温度传感器 ---- */
int  temp_open(void);              /* 打开 I2C 总线 */
void temp_close(void);
int  temp_read_100(void);          /* 读当前温度，返回 1/100℃(有符号) */

/* ---- 光电开关(样品箱门) ---- */
int  door_open(void);              /* 打开 /dev/light_E */
void door_close(void);
int  door_read_state(void);        /* 阻塞读门状态(变化时返回)：1=遮光(门开) 0=未遮光(门关) -1=出错 */

/* ---- LED 数码管 ---- */
int  digitron_open(void);
void digitron_close(void);
void digitron_show(const char *text);   /* 在 12 位数码管上显示数字串 */
void digitron_clear(void);

/* ---- 键盘(数码管板载按键, /dev/input/event0) ---- */
int  key_open(void);
void key_close(void);
/* 非阻塞读取一次按键，返回键码；无按键返回 -1 */
int  key_read_once(void);

#endif /* __DEVICE_H__ */
