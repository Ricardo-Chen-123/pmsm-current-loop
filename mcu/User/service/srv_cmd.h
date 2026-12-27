#ifndef SRV_CMD_H
#define SRV_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 上位机命令行解析器（纯 C，不依赖 HAL / CMSIS，可在 PC 直接编译单测）。
 *
 * 调用方式：srv_telem 把串口收到的字节按 '\n' 组装成一行后调用 SrvCmd_HandleLine()。
 * 所有回复通过 write_fn 回调输出（字符串已带 "\r\n"），由调用方决定走哪个发送通道。
 *
 * 支持的命令（不区分大小写，参数间可多个空格/Tab，行尾允许 \r\n）：
 *   PING                  -> PONG state=IDLE faults=0x0 tlm_ms=5 bin=1 iq_ref=0
 *   START                 -> App_Sm_RequestRun(true)，回复 OK START
 *   STOP                  -> App_Sm_RequestRun(false)，回复 OK STOP
 *   FAULT CLR / CLRFLT    -> 清除故障位并请求回 IDLE
 *   GET PARAM / PARAM     -> 回读当前生效 PI/限幅参数
 *   SET Kp|Ki|Kpd|Kid|Ilim <v> -> 双缓冲参数更新（经 SrvParam_Update/Cfg_Validate 校验）
 *   IQREF <v> / STEP <v>  -> 设置 q 轴电流参考（按 i_limit_a 限幅，本身不强开 PWM）
 *   BIN 0 | BIN 1         -> 0=FireWater 文本遥测，1=JustFloat 二进制遥测
 *   TLM <ms>              -> 遥测上报周期（毫秒，0=关闭周期上报，最小 1ms）
 *   SWEEP ...             -> 板载 DFT 扫频尚未实现，明确回 ERR SWEEP_NOT_IMPL
 */
typedef void (*SrvCmdWriteFn)(const char *s, void *user);

void SrvCmd_HandleLine(const char *line, SrvCmdWriteFn write_fn, void *user);

#ifdef __cplusplus
}
#endif

#endif
