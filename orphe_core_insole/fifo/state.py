"""
FIFO 収集ループの状態

    NotifyQueue   notify を待てるキュー（応答待ちに使う）
    FifoLoopState 1 収録ぶんの回収済みデータ・再要求キュー・欠損の計上
    DrainBudget   stop() 後の回収フェーズの時間予算

BLE には触らない。recorder.py が組み合わせて使う。
"""

from __future__ import annotations

import asyncio
import time
from collections import deque
from dataclasses import dataclass
from typing import Literal

from .protocol import (
    FIFO_CATCHUP_MAX_BUDGET_FACTOR,
    FIFO_MAX_CARRY_OVER_SERIALS,
    FIFO_RING_BUFFER_CAPACITY,
    FifoLayout,
    UINT16_MAX,
    FifoRequestRange,
    build_requests_from_serials,
    serial_distance,
)


class NotifyQueue:
    """notify を積んでおき、タイムアウト付きで取り出せるキュー"""

    def __init__(self) -> None:
        self._items: deque[bytes] = deque()
        self._event = asyncio.Event()

    def push(self, data: bytes) -> None:
        self._items.append(data)
        self._event.set()

    def drain(self) -> None:
        """溜まっている受信を捨てる（コマンドを送る直前やモード切替直後に使う）"""
        self._items.clear()
        self._event.clear()

    async def wait(self, timeout_sec: float) -> bytes | None:
        """先頭を取り出す。timeout_sec 待っても来なければ None"""
        deadline = time.monotonic() + max(0.0, timeout_sec)
        while not self._items:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self._event.clear()
            try:
                await asyncio.wait_for(self._event.wait(), remaining)
            except asyncio.TimeoutError:
                return None
        return self._items.popleft()


# 回復できない欠損の原因
#   ring_overflow       追従が間に合わず FW のリングバッファが上書きされた
#   carryover_overflow  再要求キューが上限を超えたので諦めた
#   fw_nodata           再要求したが FW にもうデータが無かった
#   resync_backlog      再同期したとき、要求範囲より古くて取りに行かなかったバックログ
#   stopped_pending     収録を止めるまでに回収できなかった末尾
FifoLossReason = Literal['ring_overflow', 'carryover_overflow', 'fw_nodata', 'resync_backlog', 'stopped_pending']


@dataclass(frozen=True)
class FifoLossEvent:
    reason: FifoLossReason
    dropped: int


class FifoLoopState:
    """ポーリングループ 1 収録ぶんの状態"""

    def __init__(self) -> None:
        # 最後まで要求し終えたシリアル番号。None は未同期（次のポーリングで取り直す）
        self.last_serial: int | None = None
        # 次のループで再要求する範囲（BLE で落ちたぶん）
        self.carry_over: list[FifoRequestRange] = []
        # 回収したパケット（シリアル番号 → 生データ）
        self.raw_store: dict[int, bytes] = {}
        # 回復できずに失った累計シリアル数
        self.dropped = 0
        # まだ通知していない欠損
        self.loss_events: list[FifoLossEvent] = []
        # last_serial が None なのが再同期によるものか（開始直後と区別する）
        self.resync_pending = False
        # 現在のシリアル番号の応答で、1 以上の蓄積数を見たことがあるか
        self.saw_accumulated = False
        # 未同期のまま蓄積数 0 を最初に見たときの現在のシリアル番号（蓄積数を返さない FW の判定用）
        self.first_serial_seen: int | None = None
        # FW が蓄積数を返さない（CORE 3.0 の 20260905.1 より前）と判定したか。
        # True の間は、未同期のとき現在のシリアル 1 件から要求を始める
        self.no_accumulated_count = False
        # 最後に要求し終えていたシリアル番号（再同期で last_serial が None になっても残す）
        self.last_known_serial: int | None = None
        # 収録範囲の起点と、起点からの最大距離
        self.first_stored_serial: int | None = None
        self.stored_span_max = 0
        # 追従遅れがこれを超えたぶんを回復不能とする上限 packet 数。最初のデータパケットの形式で決まる
        # （INSOLE 8 サンプル形式は 750）。開始時は FW バッファを消去するので、決まる前に上限へ届くことはない
        self.ring_capacity = FIFO_RING_BUFFER_CAPACITY
        # 1 パケットのサンプル数（INSOLE 4 / 8、CORE 8。未受信なら None）
        self.frames_per_packet: int | None = None

    def note_packet_layout(self, layout: FifoLayout) -> None:
        """受信したデータパケットの形式に ring_capacity / frames_per_packet を合わせる"""
        self.frames_per_packet = layout.samples
        self.ring_capacity = layout.ring_capacity

    def carry_over_count(self) -> int:
        return sum(count for _, count in self.carry_over)

    def note_stored(self, serial: int) -> None:
        """
        格納したシリアル番号で収録範囲を広げる

        起点より手前のシリアル番号が来たら起点を巻き戻す（そうしないと距離が約 65536 になり、
        finalize_pending_loss が存在しない大量の欠損を計上する）。収録範囲は半周未満の前提。
        """
        if self.first_stored_serial is None:
            self.first_stored_serial = serial
            self.stored_span_max = 0
            return
        forward = serial_distance(self.first_stored_serial, serial)
        backward = serial_distance(serial, self.first_stored_serial)
        if backward < forward:
            self.first_stored_serial = serial
            self.stored_span_max += backward
        elif forward > self.stored_span_max:
            self.stored_span_max = forward

    def note_span_target(self, serial: int) -> None:
        """停止時の回収目標まで収録範囲を延ばす（回収できなかった末尾も欠損として数えるため）"""
        if self.first_stored_serial is None:
            return
        forward = serial_distance(self.first_stored_serial, serial)
        if forward > UINT16_MAX / 2:
            return
        self.stored_span_max = max(self.stored_span_max, forward)

    def finalize_pending_loss(self) -> int:
        """
        収録終了時、範囲内で格納も欠損計上もされていないシリアルを stopped_pending として計上する

        これで「範囲内のシリアル数 = 回収数 + dropped」が成り立つ。戻り値は今回計上した数。
        """
        if self.first_stored_serial is None:
            return 0
        pending = self.stored_span_max + 1 - len(self.raw_store) - self.dropped
        if pending <= 0:
            return 0
        self.dropped += pending
        self.loss_events.append(FifoLossEvent('stopped_pending', pending))
        return pending

    def calc_request_range(self, current_serial: int, accumulated: int, max_new_request: int) -> tuple[int, int]:
        """新しく要求する (開始シリアル, 件数)"""
        if self.last_serial is not None:
            self.last_known_serial = self.last_serial
        if self.last_serial is None:
            # 蓄積数を返さない FW（CORE 3.0 の 20260905.1 より前）は蓄積数が常に 0 で、そのままだと
            # 収録が始まらない。「蓄積数を一度も見ていないのにシリアルだけ進む」ことで見分け、
            # 現在のシリアル 1 件から要求を始める（蓄積数を返す FW の「まだ何も溜まっていない」とは区別する）
            legacy_lost = 0
            if accumulated > 0:
                self.saw_accumulated = True
            elif not self.saw_accumulated:
                if self.first_serial_seen is None:
                    self.first_serial_seen = current_serial
                elif current_serial != self.first_serial_seen:
                    self.no_accumulated_count = True
            if accumulated == 0 and self.no_accumulated_count:
                accumulated = 1
                # 再同期では取り残した件数を FW から聞けないので、最後に要求済みだったシリアルからの距離で数える
                if self.resync_pending and self.last_known_serial is not None:
                    legacy_lost = max(0, serial_distance(self.last_known_serial, current_serial) - 1)
            request_size = min(accumulated, max_new_request)
            # 再同期のときは直近 request_size 件だけ要求するので、それより古いバックログは失われる。
            # 開始直後（resync_pending=False）はバッファを消去済みなので欠損ではない
            if self.resync_pending:
                lost = max(0, accumulated - request_size) + legacy_lost
                if lost > 0:
                    self.dropped += lost
                    self.loss_events.append(FifoLossEvent('resync_backlog', lost))
                self.resync_pending = False
            start = (current_serial - (request_size - 1)) % UINT16_MAX if request_size > 0 else 0
            return start, request_size

        need = serial_distance(self.last_serial, current_serial)
        if need > self.ring_capacity:
            # 遅れすぎてリングバッファが上書きされたぶんは回復できない
            skip = need - self.ring_capacity
            self.last_serial = (self.last_serial + skip) % UINT16_MAX
            self.carry_over = []
            self.dropped += skip
            self.loss_events.append(FifoLossEvent('ring_overflow', skip))
            need = serial_distance(self.last_serial, current_serial)
        return (self.last_serial + 1) % UINT16_MAX, min(need, max_new_request)

    def update_after_response(self, ble_loss: set[int], new_no_data: set[int],
                              start_serial: int, request_size: int) -> Literal['resync', 'ok']:
        """応答を受けて last_serial と carry_over を進める"""
        # 要求し終えた範囲の末尾を覚えておく（no-data で再同期しても、ここまでは carry_over / fw_nodata 側で計上済み）
        if request_size > 0:
            self.last_known_serial = (start_serial + request_size - 1) % UINT16_MAX
        if ble_loss:
            self.carry_over += build_requests_from_serials(ble_loss)
            pending = self.carry_over_count()
            if pending > FIFO_MAX_CARRY_OVER_SERIALS:
                # 再要求しきれないので諦める（回復不能）
                self.dropped += pending
                self.loss_events.append(FifoLossEvent('carryover_overflow', pending))
                self.carry_over = []
                self.last_serial = None
                self.resync_pending = True
                return 'resync'
        if new_no_data:
            # 新しく要求した範囲に no-data → 現在のシリアル番号から取り直す。
            # carry_over は残す（捨てると散発的な欠損がそのまま失われる）
            self.last_serial = None
            self.resync_pending = True
        elif request_size > 0:
            self.last_serial = (start_serial + request_size - 1) % UINT16_MAX
        return 'ok'


class DrainBudget:
    """
    「無音が budget_sec 続いたら諦める」時間予算

    データが届く間は note_progress() で期限が延び、budget_sec × 10 の絶対期限で打ち切る。
    """

    def __init__(self, budget_sec: float, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        self.budget_sec = max(0.0, budget_sec)
        self.deadline = now + self.budget_sec
        self.hard_deadline = now + self.budget_sec * FIFO_CATCHUP_MAX_BUDGET_FACTOR

    @property
    def expired(self) -> bool:
        return self.remaining_sec() <= 0

    def remaining_sec(self) -> float:
        return max(0.0, min(self.deadline, self.hard_deadline) - time.monotonic())

    def note_progress(self) -> None:
        self.deadline = min(time.monotonic() + self.budget_sec, self.hard_deadline)
