"""1-based Binary Min-Heap and naive ListPriorityQueue for A* Open List.

Heap array representation uses standard 1-based indexing (slot 0 is unused,
root is at index 1, active elements occupy indices 1 .. size):
    - parent_index(i)      = i // 2
    - left_child_index(i)  = 2 * i
    - right_child_index(i) = 2 * i + 1
"""

from __future__ import annotations

from typing import Generic, TypeVar

T = TypeVar("T")

OPEN_LIST_MODES: tuple[str, ...] = ("heap", "list_pq")


def parent_index(i: int) -> int:
    """Return 1-based parent index `i // 2` of child node `i` (`i >= 2`)."""
    return i // 2


def left_child_index(i: int) -> int:
    """Return 1-based left child index `2 * i` of node `i` (`i >= 1`)."""
    return 2 * i


def right_child_index(i: int) -> int:
    """Return 1-based right child index `2 * i + 1` of node `i` (`i >= 1`)."""
    return 2 * i + 1


class ListPriorityQueue(Generic[T]):
    """Naive Priority Queue on an unsorted list (O(1) push, O(N) linear-scan pop).

    Kept as a clean baseline to compare against 1-based `BinaryMinHeap` (O(log N)).
    """

    __slots__ = ("data", "heap_ops")

    def __init__(self) -> None:
        self.data: list[T] = []
        self.heap_ops: int = 0

    def __len__(self) -> int:
        return len(self.data)

    def __bool__(self) -> bool:
        return bool(self.data)

    def push(self, item: T) -> None:
        """Append `item` in O(1)."""
        self.data.append(item)
        self.heap_ops += 1

    def pop(self) -> T:
        """Find and remove the minimum element via linear scan in O(N)."""
        data = self.data
        if not data:
            raise IndexError("pop from an empty ListPriorityQueue")
        best_idx = 0
        best_item = data[0]
        for idx in range(1, len(data)):
            if data[idx] < best_item:  # type: ignore[operator]
                best_idx = idx
                best_item = data[idx]
        self.heap_ops += len(data)
        data[best_idx] = data[-1]
        data.pop()
        return best_item


class BinaryMinHeap(Generic[T]):
    """1-based Binary Min-Heap (`parent = i // 2`, `children = 2*i, 2*i + 1`).

    Index 0 is an unused slot (`None`); active items live at `data[1 .. size]`
    with the minimum always at root `data[1]`.
    """

    __slots__ = ("data", "heap_ops")

    def __init__(self) -> None:
        self.data: list[T] = [None]  # type: ignore[list-item]
        self.heap_ops: int = 0

    def __len__(self) -> int:
        return len(self.data) - 1

    def __bool__(self) -> bool:
        return len(self.data) > 1

    def peek(self) -> T:
        """Return the minimum item at root `data[1]` in O(1)."""
        if len(self.data) <= 1:
            raise IndexError("peek from an empty BinaryMinHeap")
        return self.data[1]

    def is_valid(self) -> bool:
        """Verify 1-based layout (`data[0] is None`) and min-heap invariant `data[i // 2] <= data[i]`."""
        data = self.data
        if not data or data[0] is not None:
            return False
        for i in range(2, len(data)):
            if data[i] < data[i // 2]:  # type: ignore[operator]
                return False
        return True

    def push(self, item: T) -> None:
        """Insert `item` at the end and sift up via `parent_index = i // 2` in O(log N)."""
        data = self.data
        data.append(item)
        self.heap_ops += 1

        i = len(data) - 1
        while i > 1:
            p_idx = i // 2
            if data[i] < data[p_idx]:  # type: ignore[operator]
                data[i], data[p_idx] = data[p_idx], data[i]
                i = p_idx
            else:
                break

    def pop(self) -> T:
        """Remove and return root `data[1]`, sifting down via `2*i` and `2*i + 1` in O(log N)."""
        data = self.data
        size = len(data) - 1
        if size <= 0:
            raise IndexError("pop from an empty BinaryMinHeap")

        self.heap_ops += 1
        min_item = data[1]
        last_item = data.pop()
        size -= 1
        if size > 0:
            data[1] = last_item
            i = 1
            while True:
                left_idx = 2 * i
                if left_idx > size:
                    break
                right_idx = 2 * i + 1
                smallest_idx = left_idx
                if right_idx <= size and data[right_idx] < data[left_idx]:  # type: ignore[operator]
                    smallest_idx = right_idx

                if data[smallest_idx] < data[i]:  # type: ignore[operator]
                    data[i], data[smallest_idx] = data[smallest_idx], data[i]
                    i = smallest_idx
                else:
                    break

        return min_item
