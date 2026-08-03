# A2 构建报告

- 工程：`MSPM0G3507_ADAPTIVE_LINE_FOLLOWER`
- 版本标识：`READY A2 LEAN_FUSION`
- 构建日期：2026-07-23
- 工具：TI Arm Clang 5.1.1 LTS、MSPM0 SDK 2.02.00.05、SysConfig
- 构建命令：`gmake clean` 后 `gmake -f Makefile -j 8 all`
- 结果：SysConfig、全部 C 文件编译和链接成功，无编译错误。
- Flash 使用：0x82A0 / 0x20000 字节
- SRAM 使用：0x5DB / 0x8000 字节
- 输出：`release\MSPM0G3507_ADAPTIVE_LINE_FOLLOWER_A2_LEAN_FUSION.out`
- 文件大小：391544 字节
- SHA-256：`45A79F1378CDE2017828B8F232CDD916905410ABD1F3E166FE976D5E859B73DC`

A1 固件继续保存在 `release\MSPM0G3507_ADAPTIVE_LINE_FOLLOWER_A1.out`。原 V8.5 工程及固件未修改。
