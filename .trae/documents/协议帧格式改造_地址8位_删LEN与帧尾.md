# 协议帧格式改造：地址扩 8 位 + 删除 LEN / TAIL

## Context（为什么改）
`bsw_proto` 是 BFSK 链路全节点共享的"协议宪法"。当前线缆帧为
`HEAD(0xFF) | ADDR(DST<<4|SRC,1B) | TYPE_INFO(1B) | LEN(1B) | PAYLOAD(转义) | CRC16(转义,低先) | TAIL(0x00)`。
用户要求：把 DST/SRC 由各 4 位扩为各 8 位（ADDR 拆成两个独立字节），并删除 LEN 字节与 TAIL 字节。
删除 LEN/TAIL 腾出的空间正好容纳扩宽后的地址；帧边界改由 **HEAD + TYPE_INFO→定长查表 + 字节计数** 隐式判定（CRC 收满即结束，无帧尾）。

## 已确认决策（用户已选）
- **决策 A（仅扩字段位宽，最小改动）**：节点编号表不变（井上 0 / 中继 1~13 / 底节 0xE=14），**广播仍 0x0F**。`BSW_NODE_ADDR_UNKNOWN/INVALID`(0xFF) 哨兵、`bsw_freq_storage`/`app_remote_cmd` 范围校验、应答时隙(`id×step`) **全部不动**。地址值仍 ≤0xF，只是线缆字段占满 1 字节。
- **决策 B**：ALARM 链路告警载荷由 1 字节 `(node<<4)|downstream` 扩为 **2 字节 `[node(1)][downstream(1)]`**。
- **转义规则保留**：仅 PAYLOAD/CRC16 转义（FF→FE01、00→FE02、FE→FE03）；DST/SRC/TYPE_INFO 在固定位置**不转义**；HEAD 仍 0xFF 不转义。
- **CRC-16/CCITT-FALSE 覆盖**改为 `DST+SRC+TYPE_INFO+PAYLOAD`（原始字节，去掉 LEN）。

## 新帧格式
```
HEAD(0xFF,1B) | DST(1B) | SRC(1B) | TYPE_INFO(TYPE<<4|MN,1B) | PAYLOAD(转义) | CRC16(转义,低字节先)
```
- 最小帧 `PROTO_FRAME_MIN` = 1+1+1+1+2 = **6**（空载荷不存在，最短为 QUERY/CONTROL/ALIVE 等 1 字节载荷；6 为头部+CRC 下限）。
- 最坏线缆字节 = 4 + 2×10 + 2×2 = **28**，`PROTO_FRAME_MAX` 仍取 **64**（与调制器 `BSW_BFSK_MOD_MAX_BYTES` 一致）。

## 实施步骤（按文件）

### 1. BSW/bsw_proto/bsw_proto.h
- 删 `PROTO_TAIL`(L114)、`PROTO_ADDR_NIBBLE_MASK`(L122)；新增 `PROTO_MSG_NUM_MASK (0x0Fu)`（TYPE_INFO 仍 4 位打包，供 type/msg_num 掩码）。
- `PROTO_FRAME_MIN` 7→**6**（L152，删 TAIL 下限注释）；`PROTO_FRAME_MAX` 注释改最坏 28、值留 64（L134-143）。
- 新增载荷定长常量（单一事实源，BSW 不得 include APP 头）：
  - `PROTO_CONTROL_SCAN_PAYLOAD_SIZE (1u)`、`PROTO_ASK_FREQ_PAIR_PAYLOAD_SIZE (4u)`。
  - `PROTO_ALARM_LINK_FAIL_PAYLOAD_SIZE`/`..._RESTORE_...` 1u→**2u**（L394/397），枚举注释 L240-241 改 `[node(1)][downstream(1)]`。
- **修正陈旧注释**：L196 `PROTO_CONTROL_SCAN`"(空)"→`[target(1)]`（实测发送端带 1 字节目标，见风险①）。
- 错误码枚举(L249-263)：删 `PROTO_ERR_BAD_TAIL`（0x02 编号留空洞，注释"保留"，其余值不重排）；`LEN_MISMATCH` 注释改"线缆字节数与 TYPE_INFO 推导长度不符/状态不符"；`ADDR_OUT_OF_RANGE` 注释"DST/SRC>0x0F"。
- 删 `proto_addr_pack/unpack` 声明(L441/448)（仅 .c 内部用，无 APP 调用者）；保留 `proto_addr_t{dst,src}`、`proto_type_info_pack/unpack`。
- `PROTO_ADDR_IS_VALID(a)`(L541) 改 `((a) <= BSW_NODE_ID_ADDR_MAX)`（已 include bsw_node_id.h，值 15）。
- 新增查表 API：`proto_err_t proto_payload_len_lookup(uint8_t type_info, uint8_t *p_len);`
- 同步帧图/CRC 覆盖注释(L8-40)、告警流程描述(L74/84)、`proto_rx_feed_bit` 注释(L586-591)。

### 2. BSW/bsw_proto/bsw_proto.c
- 删 `proto_addr_pack/unpack`(L59-75)；`proto_type_info_pack/unpack`(L83/91/92) 改用 `PROTO_MSG_NUM_MASK`。
- **新增 `proto_payload_len_lookup`**：解包 TYPE_INFO 后双层 switch，显式枚举合法 ID，长度全部引用 SIZE 宏：
  - QUERY 0/1/4/5 → `PROTO_CMD_PAYLOAD_SIZE`(1)
  - CONTROL 5 → `PROTO_CONTROL_SCAN_PAYLOAD_SIZE`(1)
  - ASK 0xB → `PROTO_ASK_FREQ_PAIR_PAYLOAD_SIZE`(4)
  - RESPOND 0/1/4/5/6 → 5/2/9/1/1（现有宏）
  - ALARM 4/5 → 2
  - 废弃 ID（QUERY 2/3、CONTROL 0~4、ALARM 0~3、ASK 0/8/9/A 等）落 default → `UNKNOWN_MSG`；未知 TYPE → `UNKNOWN_TYPE`。
- 转义函数(L110/132)：`case PROTO_TAIL`→`case 0x00u`，还原 0x00u（规则保留）；内部 marker 可改名 `MARK_ZERO`。
- **pack**(L140-205)：写 HEAD/DST/SRC/TYPE_INFO（直接写 `frame->addr.dst/.src`）；crc_buf=DST,SRC,TYPE,payload（删 addr/len）；删 LEN(L181-183)、TAIL(L199-201)；新增 `payload_len == lookup` 一致性校验（不符返回 `LEN_MISMATCH`，兜住 ALARM 迁移遗漏）。
- **unpack**(L209-324)：buf[1..3]=dst/src/type；lookup 得 need_len；从 idx=4 按计数解转义 need_len+2 字节，**删 TAIL 扫描**(L251-259)；字节不足→`LEN_MISMATCH`；CRC 后多余字节忽略；crc_buf=dst,src,type,payload。
- **validate**(L328-357)：HEAD、≥6、dst/src≤0xF、buf[3] 经 lookup 合法；删 TAIL/LEN 检查。
- **RX 位状态机**：
  - `rx_phase_t`(L369-377) → `SEEK_HEAD/DST/SRC/TYPE_INFO/PAYLOAD/CRC`（删 ADDR/LEN/TAIL）。
  - ctx(L399-401) `addr_byte/len_byte` → `dst_byte/src_byte`（保留 type_byte）。
  - 锁头后→DST；DST 阶段早期过滤 `accept=(byte==local_addr)||(byte==BSW_NODE_ADDR_BROADCAST)`，存 dst_byte→SRC。
  - SRC 阶段凑 8bit，`PROTO_ADDR_IS_VALID` 校验否则弃帧，存 src_byte→TYPE_INFO。
  - TYPE_INFO 阶段调 lookup，错则 `_rx_seek_head(err)`；`need_len==0` 直接进 CRC，否则 PAYLOAD。
  - `_rx_feed_escaped_byte` 阶段推进(L519-527)：payload 满→CRC；**CRC 满→直接 `_rx_finish_and_check_crc` 并 return**（无 TAIL）。
  - `_rx_finish_and_check_crc` crc_buf(L551-556)=dst,src,type,payload。
  - `proto_rx_take_failed_src`(L605) `*p_src=p->src_byte`（去掩码）；删 TAIL case(L709-718)。
  - `proto_rx_init` 不截断 local_addr 的 0xFF 哨兵 rationale(L578-582) 保留。

### 3. APP：ALARM 载荷 2 字节（同一提交内改完，否则编译断）
统一改 `payload[0]=node; payload[1]=down;`，解析直接取两字节（去 `>>4`/`&MASK`），长度用 SIZE 宏(=2)：
- 构造：`app_msg_send.c:143-145`（`msg_send_report_link_alarm`）、`app_frame_handler.c:1230-1231`（`_build_link_fail_alarm`）。
- 解析：`app_frame_handler.c:408-409`（中继透传学习/清缓存，守卫≥2）、`:1127-1128`（`_handle_alarm_link_fail`）、`:1159-1160`（`_handle_alarm_link_restore`）、`app_remote_cmd.c:538-539/547-548`（井上回显）。
- 同步注释：`app_msg_send.c:122-123`、`app_frame_handler.c:1110/1143/1218-1219`、`app_remote_cmd.c:537/546`。

### 4. APP/app_link：时序预算 + 故障缓存
- **空中时长预算**（ALARM 载荷 1→2 的必然连带）：
  - `APP_LINK_SHORT_FRAME_AIR_MS`(L67) **11U→12U**：新最坏短帧=HEAD1+DST1+SRC1+TYPE1+ALARM载荷转义4+CRC转义4=12；注释删 LEN/TAIL、改 DST/SRC。
  - `APP_LINK_DATA_FRAME_AIR_MS`(L74) **27U→26U**：RESPOND_FREQ 最坏=4+18+4=26；注释同步。
  - 影响 L95 逐跳存活超时与查询超时（预算变长，安全）。
- **故障缓存**(L684/685/710/716/717)：掩码作用于调用方传入的**地址值**（非载荷 nibble），决策 A 下值仍 ≤0xF，语义不变；把 `PROTO_ADDR_NIBBLE_MASK` 换成 `BSW_NODE_ID_ADDR_MAX`(=15)，三元组结构不动。

### 5. 文档同步（编辑既有文件，非新建）
- `01_Docs/02_design/统一帧协议.md`：帧布局/字段位宽（值仍≤0xF）、FRAME_MIN=6、删 TAIL 论证段、CONTROL_SCAN 载荷=[target(1)]、ALARM 2 字节、CRC 覆盖、错误码表、常量表（HEADER_SIZE=4 不变、FIXED_SIZE 7→6；MAX 文档若写 80 顺手对齐 64）。
- `README.md:197-205` 帧图/CRC 行。

## 关键风险（已裁决）
1. **CONTROL_SCAN 长度=1（非 0）**：实测 `app_remote_cmd.c:126-127` 发 `[target(1)]`，`app_frame_handler.c:354-358` 靠 payload[0] 路由。头注释"(空)"陈旧。lookup 必须返回 1，否则扫频命令全灭。→ 已定 1 并修注释。
2. **短帧空中预算 11→12**：ALARM 扩 2 字节后最坏短帧变长，必须同步否则存活/查询超时偏短。→ 已纳入步骤 4。
3. **故障缓存掩码**：作用于地址值非 nibble，决策 A 下仅换宏名，结构不动。→ 已核实。
4. 广播接收 `bsw_proto.c:660-661` 现状无条件收 0xF（与 h 注释略有出入）——决策 A 保持现状，不顺手修。
5. 不动项：`bsw_node_id.*`、`bsw_freq_storage`、`app_remote_cmd.c:167/209`(val>14)、reply_delay、`bsw_bfsk_mod.h`(64≥28)。

## 验证
- **编译**：Keil ARMCC 全量构建零警告（C90，新代码声明置顶随现状）。
- **主机环回（可选，gcc）**：编 `bsw_proto.c`+`bsw_node_id.c`，stub `mcal_syscfg.h`（供 `MCAL_SYS_CFG_BIT_PERIOD_MS`）。用例：
  - 全部合法 (TYPE,MSG_NUM) pack→unpack 往返一致（含 SCAN=1、ALARM 2 字节、载荷含 FF/00/FE）。
  - pack 输出按 MSB-first 逐 bit 喂 `proto_rx_feed_bits`→`take_frame` 与原帧一致。
  - 坏 CRC→ERROR 且 `take_failed_src==src`；错 dst 静默弃帧；废弃 ID 拒收。
- **grep 零残留**（02_MCU_Code）：`PROTO_TAIL|PROTO_ADDR_NIBBLE_MASK|RX_PHASE_(ADDR|LEN|TAIL)|addr_byte|len_byte|BAD_TAIL|payload\[0\] >> 4`。
- **上机**：井上查询→井下回包；心跳巡检+中继断下行→LINK_FAIL/RESTORE 2 字节回显、故障缓存捷径重报与 RESTORE 清缓存。