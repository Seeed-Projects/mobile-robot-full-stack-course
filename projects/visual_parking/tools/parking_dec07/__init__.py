"""December 7 parking geometry with the current runtime's safety evidence."""
from . import slot_search
from .partial_slot import reverse_preview

VERSION = "2026-12-07-morning"


def search_tape(image, support, *, body_length_m, expected_width_m, expected_depth_m=None):
    return slot_search.search_tape_slots(image, support, body_length_m=body_length_m,
                                       expected_width_m=expected_width_m)


def refresh_tape(image, support, previous, *, expected_width_m, expected_depth_m=None):
    return slot_search.refresh_corner_evidence(image, support, previous, expected_width_m)
