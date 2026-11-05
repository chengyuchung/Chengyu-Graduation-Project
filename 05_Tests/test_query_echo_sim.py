# -*- coding: gbk -*-
"""链路正确性回归测试：井下查询 → 井上回显（含逐跳 ACK / 转发 / 频点方向）。

本测试不在硬件上跑，而是用纯 Python 复刻
app_frame_handler.c 里 app_frame_handler_dispatch() 的业务分发与转发逻辑，
验证一条"井上发起查询 → 中继逐跳转发 → 井下生成 RESPOND → 沿原路上行 →
井上回显"整条链路上的四件事：

    1. 帧头 dst/src 与 payload[0]（端到端 目标/来源 地址）填得对不对；
    2. 温压数据字段（温度 2 字节 + 压力 2 字节 kPa）打包/解包对不对；
    3. 转发方向、回传方向、以及发送侧频点方向（tx_dir → 上行/下行频对）
       是不是与该跳的来源/对侧一致；
    4. 井上端点收到 RESPOND/ALARM 后是否回了"终接 ACK"——没回的话，末级中继的
       可靠发送缓冲（app_msg_send_frame）会停在 waiting_ack，按 5s×3 空转重传，
       导致井上重复回显。本测试用 pending 计数把它量化：全部闭环必须归零。

运行：
    py test_query_echo_sim.py
"""

import unittest

# ---- 协议常量（镜像 bsw_proto.h）----
QUERY, CONTROL, ASK, RESPOND, ALARM = 0x0, 0x1, 0x2, 0x3, 0x4
ASK_ACK, ASK_NACK = 0x9, 0xA
QUERY_TEMP_PRESS = 0x0
RESPOND_TEMP_PRESS = 0x0

# ---- 方向（镜像 app_msg_freq.h app_freq_dir_t）----
UPLINK, DOWNLINK = 0, 1
DIR_NAME = {UPLINK: "UPLINK", DOWNLINK: "DOWNLINK"}

# ---- 节点角色（镜像 app_node_fsm 的 NODE_ROLE_*）----
SURFACE, RELAY, UNDERGROUND = "SURFACE", "RELAY", "UNDERGROUND"

# 可被中继跨侧透传的业务帧类型（镜像 _is_forwardable_frame）
FORWARDABLE = (QUERY, CONTROL, RESPOND, ALARM)


class Frame:
    """一帧协议帧（此处只关心与业务分发/方向判定相关的字段）。"""

    def __init__(self, dst, src, typ, msg, payload):
        self.dst = dst            # 帧头目的：下一跳地址
        self.src = src            # 帧头来源：上一跳地址
        self.typ = typ            # 帧类型 PROTO_TYPE_*
        self.msg = msg            # 子类型
        self.payload = list(payload)   # 首字节为端到端 目标/来源 地址

    def clone(self):
        return Frame(self.dst, self.src, self.typ, self.msg, self.payload)

    def __repr__(self):
        return "F(dst={},src={},t={},m={},p={})".format(
            self.dst, self.src, self.typ, self.msg, self.payload)


class Node:
    """镜像 app_frame_handler_dispatch + app_msg_send 的节点模型。

    pending：当前处于 waiting_ack 的可靠发送帧数（等价 app_msg_send 的单帧
    发送缓冲；本测试只关心它最终是否被逐跳 ACK 闭环清空）。
    terminal_ack：井上端点收到 RESPOND/ALARM 后是否回终接 ACK（修复开关）。
    """

    def __init__(self, addr, role, up=None, dn=None, terminal_ack=True):
        self.addr = addr
        self.role = role
        self.up = up            # 上级邻居地址（更靠井上，更小）
        self.dn = dn            # 下级邻居地址（更靠井下，更大）
        self.rx_dir = UPLINK
        self.tx_dir = UPLINK
        self.pending = 0        # waiting_ack 中的可靠发送帧数
        self.echoed = []        # 井上消费到的 RESPOND/ALARM（回显记录）
        self.sends = []         # (frame, tx_dir, wait_ack) 发送留痕
        self.terminal_ack = terminal_ack

    # ---- 辅助 ---------------------------------------------------------
    def _ack(self, req):
        return Frame(req.src, self.addr, ASK, ASK_ACK, [])

    def _emit(self, acts, frame, tx_dir, wait):
        self.sends.append((frame, tx_dir, wait))
        acts.append(("send", frame, tx_dir, wait))

    # ---- 分发（镜像 app_frame_handler_dispatch）-------------------------
    def dispatch(self, fr):
        if fr.dst != self.addr:
            return ("addr_mismatch", [])
        from_up = (fr.src < self.addr)   # 地址越小越靠井上 → src 更小 = 来自上级
        acts = []

        # 中继跨侧分支
        if self.role == RELAY and fr.typ in FORWARDABLE:
            is_local = False
            if fr.typ in (QUERY, CONTROL):
                is_local = (len(fr.payload) > 0 and fr.payload[0] == self.addr)
            if not is_local:
                # ① 回 ACK 给来源侧
                self._emit(acts, self._ack(fr),
                           UPLINK if from_up else DOWNLINK, False)
                # ② 转发到对侧，payload（端到端地址）原样保留
                peer = self.dn if from_up else self.up
                if peer is not None:
                    fwd = fr.clone()
                    fwd.dst = peer
                    fwd.src = self.addr
                    self._emit(acts, fwd,
                               DOWNLINK if from_up else UPLINK, True)
                return ("forwarded", acts)
            # is_local_cmd：落到下方本地业务分发

        # 端点路由保护：命令帧目标非本机 → 丢弃
        if fr.typ in (QUERY, CONTROL) and len(fr.payload) > 0 and fr.payload[0] != self.addr:
            return ("addr_mismatch", [])

        # 角色门禁
        if self.role == SURFACE:
            if fr.typ in (RESPOND, ALARM):
                self.echoed.append(fr)
                if self.terminal_ack:
                    # 端点终接 ACK（本次修复点）
                    self._emit(acts, self._ack(fr), DOWNLINK, False)
                return ("consumed", acts)
            if fr.typ in (QUERY, CONTROL):
                return ("role_mismatch", [])
        elif self.role == UNDERGROUND:
            if fr.typ == ALARM:
                return ("role_mismatch", [])
        else:
            if fr.typ == ALARM:
                return ("role_mismatch", [])

        # 类型分发
        if fr.typ == QUERY:
            return self._handle_query(fr, acts)
        if fr.typ == ASK:
            return self._handle_ask(fr, acts)
        return ("ok", acts)

    def _handle_query(self, fr, acts):
        if fr.msg == QUERY_TEMP_PRESS:
            # 温压回复：ACK + RESPOND（镜像 _handle_query_temp_press）
            self._emit(acts, self._ack(fr), self.tx_dir, False)
            # temp=0x0B50=2896 → 28.96℃；pkpa=0x0065=101 kPa，均小端
            data = Frame(fr.src, self.addr, RESPOND, RESPOND_TEMP_PRESS,
                         [self.addr, 0x50, 0x0B, 0x65, 0x00])
            self._emit(acts, data, self.tx_dir, True)
            return ("replied", acts)
        return ("unknown", acts)

    def _handle_ask(self, fr, acts):
        if fr.msg in (ASK_ACK, ASK_NACK):
            # ACK/NACK 到达 → app_msg_send_notify_* → 清一个 waiting_ack
            acts.append(("notify_ack", None, None, False))
            return ("ack_consumed", acts)
        return ("ok", acts)


def run_chain(nodes, initial):
    """按 FIFO 逐帧投递到 dst 节点，直到队列清空（快乐路径无超时/无环路）。

    initial 是待投递的首发帧列表（发送方的 waiting_ack 由调用方事先计入）。
    """
    by_addr = {n.addr: n for n in nodes}
    queue = list(initial)
    while queue:
        fr = queue.pop(0)
        node = by_addr[fr.dst]
        _, acts = node.dispatch(fr)
        for act in acts:
            kind = act[0]
            if kind == "send":
                _, f, tx_dir, wait = act
                if wait:
                    node.pending += 1
                if f.dst in by_addr:
                    queue.append(f)
            elif kind == "notify_ack":
                node.pending = max(0, node.pending - 1)
    return nodes


def build_topology(terminal_ack=True):
    """线性链：井上(0) — 中继1(1) — 中继2(2) — 井下(14)。"""
    surface = Node(0, SURFACE, up=None, dn=1, terminal_ack=terminal_ack)
    r1 = Node(1, RELAY, up=0, dn=2, terminal_ack=terminal_ack)
    r2 = Node(2, RELAY, up=1, dn=14, terminal_ack=terminal_ack)
    underground = Node(14, UNDERGROUND, up=2, dn=None, terminal_ack=terminal_ack)
    surface.tx_dir = DOWNLINK      # 井上只有下行侧
    underground.tx_dir = UPLINK    # 井下只有上行侧
    # 中继初始 tx_dir 也置为上行（镜像 app_link_enter 中继默认上行监听）
    r1.tx_dir = UPLINK
    r2.tx_dir = UPLINK
    return [surface, r1, r2, underground]


class TestQueryEcho(unittest.TestCase):
    def _run_query(self, terminal_ack=True):
        nodes = build_topology(terminal_ack=terminal_ack)
        surface = nodes[0]
        # 井上主动发起查询井下(14)温压：dst=下一跳(1)，payload[0]=真实目标(14)
        query = Frame(dst=1, src=0, typ=QUERY, msg=QUERY_TEMP_PRESS, payload=[14])
        surface.pending += 1   # surface 发查询走可靠通道等待 ACK
        run_chain(nodes, [query])
        return nodes

    def test_full_chain_echo_once(self):
        surface, r1, r2, underground = self._run_query(terminal_ack=True)

        # 1) 井上只回显一次（无重复回显，验证终接 ACK 消除了空转重传）
        self.assertEqual(len(surface.echoed), 1)
        echo = surface.echoed[0]

        # 2) 回显内容是端到端来源(14) + 温压数据
        self.assertEqual(echo.typ, RESPOND)
        self.assertEqual(echo.payload[0], 14)          # 真实来源 = 井下
        temp = echo.payload[1] | (echo.payload[2] << 8)
        pkpa = echo.payload[3] | (echo.payload[4] << 8)
        self.assertEqual(temp, 2896)   # 28.96℃
        self.assertEqual(pkpa, 101)    # 101 kPa

        # 3) 所有节点的可靠发送缓冲全部闭环清零（每跳都收到 ACK）
        for n in (surface, r1, r2, underground):
            self.assertEqual(n.pending, 0,
                             "node {} still waiting for ACK".format(n.addr))

    def test_forward_direction_and_end_to_end_address(self):
        surface, r1, r2, underground = self._run_query(terminal_ack=True)

        # 下行报文二跳转发的方向与端到端地址保持
        query_fwds = [f for (f, d, w) in r1.sends + r2.sends
                      if f.typ == QUERY and w]
        self.assertEqual([f.dst for f in query_fwds], [2, 14])  # 逐跳下一跳
        for f in query_fwds:
            self.assertEqual(f.payload[0], 14)   # 端到端目标不被改写

        # 上行 RESPOND 二跳转发的方向：回井下 → 井上
        resp_fwds = [(f, d) for (f, d, w) in r2.sends + r1.sends
                     if f.typ == RESPOND and w]
        # 顺序：先 relay2 向上转发(dst=1)，再 relay1 向上转发(dst=0)
        self.assertEqual([f.dst for f, d in resp_fwds], [1, 0])
        self.assertEqual([d for f, d in resp_fwds], [UPLINK, UPLINK])
        for f, d in resp_fwds:
            self.assertEqual(f.payload[0], 14)   # 端到端来源不被改写

    def test_tx_dir_matches_peer_side(self):
        surface, r1, r2, underground = self._run_query(terminal_ack=True)

        # r1 收发四种帧：查询 ACK(回井上)、查询转发(去井下)、RESPOND ACK(回井下)、
        # RESPOND 转发(去井上)。ACK 帧类型为 ASK，转发帧类型为 QUERY/RESPOND。
        acks = [(f, d) for (f, d, w) in r1.sends if f.typ == ASK]
        fwds = [(f, d) for (f, d, w) in r1.sends if f.typ in (QUERY, RESPOND)]

        q_fwd = [d for f, d in fwds if f.typ == QUERY]
        r_fwd = [d for f, d in fwds if f.typ == RESPOND]
        self.assertEqual(q_fwd, [DOWNLINK])    # 查询转发去对侧(井下)
        self.assertEqual(r_fwd, [UPLINK])      # RESPOND 转发去对侧(井上)

        # ACK 方向按 dst 区分：dst=0 是查询 ACK(回井上=UPLINK)、dst=2 是 RESPOND
        # ACK(回井下=DOWNLINK)。
        ack_up = [d for f, d in acks if f.dst == 0]
        ack_dn = [d for f, d in acks if f.dst == 2]
        self.assertEqual(ack_up, [UPLINK])
        self.assertEqual(ack_dn, [DOWNLINK])

    def test_without_terminal_ack_leaves_relay_pending(self):
        # 反例：关掉井上终接 ACK，模拟修复前的行为——末级中继的转发
        # 永远等不到 ACK，pending 不清零（等价 5s×3 空转重传）。
        surface, r1, r2, underground = self._run_query(terminal_ack=False)
        self.assertEqual(len(surface.echoed), 1)
        self.assertGreater(r1.pending, 0)   # relay1(末级中继) 卡在 waiting_ack


if __name__ == "__main__":
    unittest.main(verbosity=2)