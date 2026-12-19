"""Pemegang skor dan aturan penilaian ABU Robocon 2027 (Rulebook V1.1 bab 8-9).

Modul ini murni Python agar bisa diuji tanpa Gazebo/ROS. Semua event lapangan
dicatat lewat method `record_*`/`place_*`/`flip_sky`/`enshrine_mustika`, lalu
`score()`/`winner()` menghitung skor akhir sesuai kondisi objek saat buzzer.

Aturan penting yang dimodelkan:
  * Transfer point 5 per blok, hanya sekali per blok (permanen).
  * Earth Block: bottom layer L1=10/L2=20, middle layer L1=20/L2=40; milik
    tim yang menempatkan dan terkunci.
  * Sky Block: L1=40/L2=80; poin mengikuti warna atas yang terakhir valid
    (flip ke warna tim lain memindahkan poin; jika tidak ada warna tim di
    atas, poin tetap pada tim yang terakhir menghadap ke atas).
  * Complete Tower = 2 Earth (bottom+middle) + 1 Sky dengan warna atas tim
    tersebut. Sanctuary Mandate = >=2 Complete Tower bersamaan, >=1 di Shared
    Area; setelah tercapai bersifat permanen (latch).
  * Mustika 250 poin hanya untuk Mustika pertama yang valid di Central Pillar
    setelah Sanctuary Mandate terpenuhi.
  * Objek yang masih disentuh/dipegang robot saat buzzer tidak dihitung.
"""
from dataclasses import dataclass
from enum import Enum


class Team(str, Enum):
    RED = "red"
    BLUE = "blue"

    @classmethod
    def parse(cls, value):
        if isinstance(value, cls):
            return value
        if value is None:
            return None
        return cls(str(value).strip().lower())


class BlockType(str, Enum):
    EARTH = "earth"
    SKY = "sky"


MAX_CARRY = {"tr": 3, "br": 2}
MATCH_DURATION_S = 180.0
TRANSFER_POINTS = 5
MUSTIKA_POINTS = 250
SANCTUARY_TOWERS = 2

# (level, layer) -> points; layer 1 = bottom Earth, 2 = middle Earth, 3 = Sky
EARTH_POINTS = {
    (1, 1): 10,
    (1, 2): 20,
    (2, 1): 20,
    (2, 2): 40,
}
SKY_POINTS = {1: 40, 2: 80}


@dataclass
class Block:
    id: str
    kind: BlockType
    transferred: bool = False
    transfer_awarded: bool = False
    transfer_team: Team | None = None
    # Penempatan saat ini
    spot: str | None = None
    level: int | None = None
    layer: int | None = None
    shared: bool = False
    placed_by: Team | None = None
    earth_owner: Team | None = None
    top_color: Team | None = None
    sky_last_team: Team | None = None
    held_at_end: bool = False

    def is_placed(self):
        return self.spot is not None


class RulebookScorer:
    def __init__(self):
        self.blocks = {}
        self.sanctuary = {Team.RED: False, Team.BLUE: False}
        self.mustika_enshrined_by = None
        self.mustika_enshrined_invalid = False
        self.mustika_held_at_end = False

    # ------------------------------------------------------------------ util
    def _block(self, block_id, kind=None):
        if block_id not in self.blocks:
            if kind is None:
                raise KeyError(f"blok tidak dikenal: {block_id}")
            self.blocks[block_id] = Block(id=block_id, kind=BlockType(kind))
        block = self.blocks[block_id]
        if kind is not None and block.kind is not BlockType(kind):
            raise ValueError(
                f"{block_id} bertipe {block.kind.value}, bukan {kind}"
            )
        return block

    @staticmethod
    def _level(level):
        level = int(level)
        if level not in (1, 2):
            raise ValueError("level harus 1 atau 2")
        return level

    def _blocks_on_spot(self, spot, layer):
        return [
            b
            for b in self.blocks.values()
            if b.spot == spot and b.layer == layer and not b.held_at_end
        ]

    # --------------------------------------------------------------- events
    def record_transfer(self, block_id, team, kind=None):
        """TR tim `team` meletakkan blok di Transfer Area (5 poin, sekali)."""
        block = self._block(block_id, kind)
        block.transferred = True
        if not block.transfer_awarded:
            block.transfer_awarded = True
            block.transfer_team = Team.parse(team)
            return True
        return False

    def place_earth(
        self, block_id, team, spot, level, layer, shared=False
    ):
        """Earth Block ditempatkan pada Building Spot (layer 1/2)."""
        block = self._block(block_id, BlockType.EARTH)
        team = Team.parse(team)
        level = self._level(level)
        layer = int(layer)
        if layer not in (1, 2):
            raise ValueError("Earth Block hanya untuk layer 1 atau 2")
        if layer == 2 and not self._blocks_on_spot(spot, 1):
            raise ValueError("layer 2 membutuhkan Earth Block layer 1")
        if layer == 1 and self._blocks_on_spot(spot, 2):
            raise ValueError("layer 1 tidak boleh menimpa layer 2")
        # Earth yang sudah pernah ditempatkan tetap milik tim pertama (locked),
        # walaupun robot yang sama memindahkannya kembali.
        if block.earth_owner is None:
            block.earth_owner = team
        block.spot = str(spot)
        block.level = level
        block.layer = layer
        block.shared = bool(shared)
        block.placed_by = team
        block.held_at_end = False
        self._update_sanctuary()
        return True

    def place_sky(
        self, block_id, spot, level, top_color, shared=False, placed_by=None
    ):
        """Sky Block diletakkan di puncak menara (layer 3)."""
        block = self._block(block_id, BlockType.SKY)
        level = self._level(level)
        if not self._blocks_on_spot(spot, 1) or not self._blocks_on_spot(spot, 2):
            raise ValueError("Sky Block membutuhkan 2 Earth Block di bawahnya")
        block.spot = str(spot)
        block.level = level
        block.layer = 3
        block.shared = bool(shared)
        block.placed_by = Team.parse(placed_by)
        block.held_at_end = False
        block.top_color = Team.parse(top_color)
        if block.top_color is not None:
            block.sky_last_team = block.top_color
        self._update_sanctuary()
        return True

    def flip_sky(self, block_id, top_color):
        """Ubah warna atas Sky Block (flip). None = tidak ada warna tim di atas."""
        block = self._block(block_id, BlockType.SKY)
        if not block.is_placed():
            raise ValueError("Sky Block belum berada di menara")
        top_color = Team.parse(top_color)
        block.top_color = top_color
        if top_color is not None:
            block.sky_last_team = top_color
        self._update_sanctuary()
        return True

    def remove_block(self, block_id):
        """Blok terangkat/terlempar dari Building Spot."""
        block = self._block(block_id)
        block.spot = None
        block.level = None
        block.layer = None
        block.shared = False
        self._update_sanctuary()
        return True

    def mark_held_at_end(self, *block_ids, held=True):
        """Tandai blok yang masih disentuh/dikontrol robot saat buzzer."""
        for block_id in block_ids:
            self._block(block_id).held_at_end = bool(held)

    def mark_mustika_held_at_end(self, held=True):
        self.mustika_held_at_end = bool(held)

    def enshrine_mustika(self, team):
        """Mustika pertama yang valid di Central Pillar (butuh Sanctuary)."""
        team = Team.parse(team)
        if self.mustika_enshrined_by is not None:
            self.mustika_enshrined_invalid = True
            return False
        self._update_sanctuary()
        if not self.sanctuary[team]:
            return False
        self.mustika_enshrined_by = team
        return True

    # ---------------------------------------------------------- tower logic
    def _complete_towers(self, team):
        spots = {}
        for block in self.blocks.values():
            if not block.is_placed() or block.held_at_end:
                continue
            spots.setdefault(block.spot, {})[block.layer] = block
        result = []
        for spot, layers in spots.items():
            if set(layers) != {1, 2, 3}:
                continue
            bottom, middle, top = layers[1], layers[2], layers[3]
            if bottom.kind is not BlockType.EARTH:
                continue
            if middle.kind is not BlockType.EARTH:
                continue
            if top.kind is not BlockType.SKY:
                continue
            if top.top_color is not team:
                continue
            shared = bool(top.shared or middle.shared or bottom.shared)
            result.append((spot, top.level, shared))
        return result

    def complete_tower_count(self, team):
        return len(self._complete_towers(Team.parse(team)))

    def _update_sanctuary(self):
        for team in Team:
            if self.sanctuary[team]:
                continue
            towers = self._complete_towers(team)
            shared = any(shared for _, _, shared in towers)
            if len(towers) >= SANCTUARY_TOWERS and shared:
                self.sanctuary[team] = True

    def sanctuary_fulfilled(self, team):
        self._update_sanctuary()
        return self.sanctuary[Team.parse(team)]

    # --------------------------------------------------------------- scoring
    def score(self, team=None):
        """Kembalikan rincian skor untuk satu tim atau semua tim."""
        if team is not None:
            return self.score()[str(Team.parse(team).value)]
        self._update_sanctuary()
        out = {}
        for team in Team:
            transfer = 0
            earth = 0
            sky = 0
            blocks_detail = {}
            for block in self.blocks.values():
                detail = {"team": None, "points": 0, "reason": "none"}
                if block.transfer_awarded and block.transfer_team is team:
                    transfer += TRANSFER_POINTS
                    detail = {
                        "team": team.value,
                        "points": TRANSFER_POINTS,
                        "reason": "transfer",
                    }
                if block.held_at_end:
                    if block.transfer_awarded and block.transfer_team is team:
                        detail = {
                            "team": team.value,
                            "points": TRANSFER_POINTS,
                            "reason": "transfer_only_held_at_end",
                        }
                    blocks_detail[block.id] = detail
                    continue
                if block.kind is BlockType.EARTH:
                    if block.earth_owner is team and block.spot is not None:
                        pts = EARTH_POINTS.get((block.level, block.layer), 0)
                        earth += pts
                        detail = {
                            "team": team.value,
                            "points": pts,
                            "reason": "earth_placed",
                        }
                elif block.kind is BlockType.SKY:
                    if block.spot is not None and block.sky_last_team is team:
                        pts = SKY_POINTS.get(block.level, 0)
                        # Poin Sky tetap di tim terakhir yang menghadap ke atas
                        # walau warna atas sekarang None (rule 3.5.6).
                        sky += pts
                        detail = {
                            "team": team.value,
                            "points": pts,
                            "reason": "sky_top_color",
                        }
                if detail["reason"] != "none":
                    blocks_detail[block.id] = detail
            mustika = 0
            if (
                self.mustika_enshrined_by is team
                and not self.mustika_held_at_end
                and self.sanctuary[team]
            ):
                mustika = MUSTIKA_POINTS
            total = transfer + earth + sky + mustika
            placed = [
                b
                for b in self.blocks.values()
                if b.is_placed() and not b.held_at_end
            ]
            sky_up = sum(
                1
                for b in placed
                if b.kind is BlockType.SKY and b.top_color is team
            )
            l2_blocks = sum(
                1
                for b in placed
                if b.level == 2 and (
                    (b.kind is BlockType.EARTH and b.earth_owner is team)
                    or (
                        b.kind is BlockType.SKY
                        and b.sky_last_team is team
                    )
                )
            )
            l1_blocks = sum(
                1
                for b in placed
                if b.level == 1 and (
                    (b.kind is BlockType.EARTH and b.earth_owner is team)
                    or (
                        b.kind is BlockType.SKY
                        and b.sky_last_team is team
                    )
                )
            )
            out[team.value] = {
                "transfer": transfer,
                "earth": earth,
                "sky": sky,
                "mustika": mustika,
                "total": total,
                "mustika_enshrined": self.mustika_enshrined_by is team,
                "sanctuary_fulfilled": self.sanctuary[team],
                "sky_up": sky_up,
                "l2_blocks": l2_blocks,
                "l1_blocks": l1_blocks,
                "blocks": blocks_detail,
            }
        return out

    def winner(self):
        """Pemenang berdasarkan total skor lalu tie-breaker bab 9.3."""
        scores = self.score()
        red, blue = scores["red"], scores["blue"]
        if red["total"] != blue["total"]:
            return "red" if red["total"] > blue["total"] else "blue"
        for key in ("mustika_enshrined", "sky_up", "l2_blocks", "l1_blocks"):
            rv, bv = red[key], blue[key]
            if rv != bv:
                return "red" if rv > bv else "blue"
        return None
