"""Sentences that a solver says about its result, in English and Japanese.

The English text is the value, so nothing that reads an answer has to know about this. A page looks the
Japanese one up in the `ja` table next to it.
"""

from __future__ import annotations


class Say(str):
    def __new__(cls, english, ja=None):
        made = super().__new__(cls, english)
        made.ja = ja
        return made

    def __deepcopy__(self, memo):
        return self


def join(parts):
    """Several sayings in one line. Plain text is the same in both languages."""
    return Say(", ".join(parts), "、".join(getattr(p, "ja", None) or p for p in parts))


def japanese(*nested) -> dict:
    """{English: Japanese} for every sentence somewhere in the given answers."""
    found, waiting = {}, list(nested)
    while waiting:
        item = waiting.pop()
        if isinstance(item, dict):
            waiting += item.values()
        elif isinstance(item, (list, tuple)):
            waiting += item
        elif getattr(item, "ja", None):
            found[str(item)] = item.ja
    return found
