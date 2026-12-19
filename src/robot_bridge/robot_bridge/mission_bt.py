"""Behavior Tree ringan (tanpa dependensi eksternal) untuk misi BR.

Node dasar yang dipakai misi:
  * Action   -- membungkus callable; hasil bool/Status.
  * Condition -- callable -> bool.
  * Sequence -- jalankan anak berurutan; berhenti pada FAILURE/RUNNING.
  * Fallback -- coba anak berurutan sampai SUCCESS/RUNNING.
  * Retry    -- ulangi anak sampai SUCCESS atau batas percobaan habis.

Karena aksi misi (Nav2, kontrol langsung, tunggu) bersifat blocking, `tick`
biasanya selesai dalam satu panggilan; antarmuka tetap mendukung status
RUNNING agar cocok dengan pola BehaviorTree standar.
"""
from enum import Enum


class Status(str, Enum):
    SUCCESS = "SUCCESS"
    FAILURE = "FAILURE"
    RUNNING = "RUNNING"


def normalize(result):
    if isinstance(result, Status):
        return result
    return Status.SUCCESS if bool(result) else Status.FAILURE


class Node:
    def tick(self, ctx=None):
        raise NotImplementedError

    def reset(self):
        pass

    def halt(self):
        self.reset()


class Action(Node):
    def __init__(self, fn, name="action"):
        self.fn = fn
        self.name = name

    def tick(self, ctx=None):
        try:
            return normalize(self.fn(ctx))
        except Exception:
            return Status.FAILURE


class Condition(Node):
    def __init__(self, fn, name="condition"):
        self.fn = fn
        self.name = name

    def tick(self, ctx=None):
        try:
            return Status.SUCCESS if self.fn(ctx) else Status.FAILURE
        except Exception:
            return Status.FAILURE


class Sequence(Node):
    def __init__(self, children, name="sequence"):
        self.children = list(children)
        self.name = name
        self.index = 0

    def reset(self):
        self.index = 0
        for child in self.children:
            child.reset()

    def tick(self, ctx=None):
        while self.index < len(self.children):
            status = self.children[self.index].tick(ctx)
            if status is Status.RUNNING:
                return Status.RUNNING
            if status is Status.FAILURE:
                self.reset()
                return Status.FAILURE
            self.index += 1
        self.index = 0
        return Status.SUCCESS


class Fallback(Node):
    def __init__(self, children, name="fallback"):
        self.children = list(children)
        self.name = name
        self.index = 0

    def reset(self):
        self.index = 0
        for child in self.children:
            child.reset()

    def tick(self, ctx=None):
        while self.index < len(self.children):
            status = self.children[self.index].tick(ctx)
            if status is Status.RUNNING:
                return Status.RUNNING
            if status is Status.SUCCESS:
                self.reset()
                return Status.SUCCESS
            self.index += 1
        self.index = 0
        return Status.FAILURE


class Retry(Node):
    """Ulangi child sampai SUCCESS atau `attempts` percobaan gagal."""

    def __init__(self, child, attempts=2, on_retry=None, name="retry"):
        self.child = child
        self.attempts = max(1, int(attempts))
        self.on_retry = on_retry
        self.name = name
        self.tries = 0

    def reset(self):
        self.tries = 0
        self.child.reset()

    def tick(self, ctx=None):
        while self.tries < self.attempts:
            self.tries += 1
            status = self.child.tick(ctx)
            if status is Status.RUNNING:
                return Status.RUNNING
            if status is Status.SUCCESS:
                self.reset()
                return Status.SUCCESS
            self.child.reset()
            if self.tries >= self.attempts:
                break
            if self.on_retry is not None:
                cb_result = self.on_retry(ctx, self.tries)
                if normalize(cb_result) is not Status.SUCCESS:
                    self.reset()
                    return Status.FAILURE
        self.reset()
        return Status.FAILURE


def run_tree(root, ctx=None, max_ticks=1000):
    """Tick root sampai SUCCESS/FAILURE atau batas tick tercapai."""
    status = Status.RUNNING
    for _ in range(max_ticks):
        status = root.tick(ctx)
        if status is not Status.RUNNING:
            break
    return status
