"""State machine misi BR.

State:
  IDLE      -- robot diam, belum menerima start switch/sinyal mulai
  RUNNING   -- misi berjalan normal
  PAUSED    -- Freeze/Resume aktif; aktuator berhenti, misi menunggu Resume
  RECOVERY  -- langkah gagal/di-retry atau butuh pemulihan sebelum lanjut/abort
  DONE      -- misi/skor selesai (termasuk saat waktu 180 detik habis)
  ABORTED   -- misi dihentikan karena kegagalan yang tidak bisa dipulihkan

Kelas ini murni Python (tanpa ROS) supaya mudah diuji; node ROS mendaftarkan
callback `on_state` untuk mempublikasikan perubahan ke `/mission/state`.
"""
from enum import Enum


class State(str, Enum):
    IDLE = "IDLE"
    RUNNING = "RUNNING"
    PAUSED = "PAUSED"
    RECOVERY = "RECOVERY"
    DONE = "DONE"
    ABORTED = "ABORTED"


ALLOWED = {
    State.IDLE: {State.RUNNING},
    State.RUNNING: {State.PAUSED, State.RECOVERY, State.DONE, State.ABORTED},
    State.PAUSED: {State.RUNNING, State.RECOVERY, State.DONE, State.ABORTED},
    State.RECOVERY: {State.RUNNING, State.PAUSED, State.DONE, State.ABORTED},
    State.DONE: {State.IDLE},
    State.ABORTED: {State.IDLE},
}


class MissionFSM:
    def __init__(self, on_state=None):
        self.state = State.IDLE
        self.on_state = on_state
        self.history = []

    def reset(self):
        """Kembalikan state ke IDLE (dipakai sebelum sesi misi baru)."""
        self.state = State.IDLE
        self.history = []
        if self.on_state is not None:
            self.on_state(self.state.value)

    def transition(self, new):
        new = State(new)
        if new not in ALLOWED[self.state]:
            raise ValueError(
                f"transisi state tidak valid: {self.state.value} -> {new.value}"
            )
        self.history.append((self.state.value, new.value))
        self.state = new
        if self.on_state is not None:
            self.on_state(new.value)

    @property
    def frozen(self):
        return self.state is State.PAUSED

    def freeze(self):
        """Freeze/Resume: tahan misi tanpa membatalkannya."""
        if self.state in (State.RUNNING, State.RECOVERY):
            self.transition(State.PAUSED)
            return True
        return False

    def resume(self):
        """Lanjutkan misi dari PAUSED."""
        if self.state is State.PAUSED:
            self.transition(State.RUNNING)
            return True
        return False

    def recover(self):
        if self.state in (State.RUNNING, State.PAUSED):
            self.transition(State.RECOVERY)
            return True
        return False

    def abort(self, from_recovery=True):
        if self.state is State.RECOVERY or not from_recovery:
            self.transition(State.ABORTED)
            return True
        return False

    def finish(self):
        if self.state in (State.RUNNING, State.PAUSED, State.RECOVERY):
            self.transition(State.DONE)
            return True
        return False
