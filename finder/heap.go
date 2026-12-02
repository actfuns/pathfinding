package finder

// heapEntry stores the flat state index plus F and H. Keeping the priority
// values in the entry makes heap comparisons independent of the state array.
type heapEntry struct {
	Index int32
	F     float32
	H     float32
}

// minHeap is a binary heap for the A* open list, ordered by F value. When
// tieBreak is set, equal F values are ordered by H using the per-search state.
//
// It uses lazy deletion: an improved node is pushed as a new entry instead of
// updating the existing one in place. Stale entries for closed nodes are
// discarded once they reach the root. This removes the per-node heap position
// bookkeeping (and its cache-unfriendly writes) from the hot path.
type minHeap struct {
	nodes    []heapEntry
	tieBreak bool
	state    *searchStates
}

func (h *minHeap) less(a, b heapEntry) bool {
	if a.F != b.F {
		return a.F < b.F
	}
	if h.tieBreak {
		return a.H < b.H
	}
	return false
}

func (h *minHeap) Len() int { return len(h.nodes) }

// Empty reports whether the open list has no live entries. Stale entries for
// closed nodes are discarded from the root as they surface.
func (h *minHeap) Empty() bool {
	h.discardClosedRoot()
	return len(h.nodes) == 0
}

// MinF returns the smallest F among live entries. ok is false when the open
// list is empty.
func (h *minHeap) MinF() (float32, bool) {
	h.discardClosedRoot()
	if len(h.nodes) == 0 {
		return 0, false
	}
	return h.nodes[0].F, true
}

func (h *minHeap) Push(index int32, f float32) {
	h.nodes = append(h.nodes, heapEntry{Index: index, F: f, H: h.state.states[index].H})
	h.siftUp(len(h.nodes) - 1)
}

// Pop removes and returns the index with the smallest F. Callers must ensure
// the heap is non-empty (for example via Empty).
func (h *minHeap) Pop() int32 {
	h.discardClosedRoot()
	return h.popRoot()
}

// popOpen removes stale entries until it finds an open node.
func (h *minHeap) popOpen() (int32, bool) {
	for len(h.nodes) > 0 {
		index := h.popRoot()
		if !h.state.states[index].Closed {
			return index, true
		}
	}
	return 0, false
}

func (h *minHeap) popRoot() int32 {
	n := len(h.nodes)
	root := h.nodes[0]
	last := h.nodes[n-1]
	h.nodes = h.nodes[:n-1]
	if n == 1 {
		return root.Index
	}
	h.nodes[0] = last
	h.siftDown(0)
	return root.Index
}

// UpdateItem records an improved (decreased) priority for index by pushing a
// duplicate entry. The older entry is discarded lazily once the node closes.
func (h *minHeap) UpdateItem(index int32, f float32) {
	h.Push(index, f)
}

// discardClosedRoot drops entries for closed nodes sitting at the root. Every
// stale entry has an F no smaller than the live entry that replaced it, so it
// can only reach the root after the replacement has been processed.
func (h *minHeap) discardClosedRoot() {
	for len(h.nodes) > 0 && h.state.states[h.nodes[0].Index].Closed {
		h.popRoot()
	}
}

func (h *minHeap) siftUp(pos int) {
	entry := h.nodes[pos]
	for pos > 0 {
		parent := (pos - 1) >> 1
		parentEntry := h.nodes[parent]
		if !h.less(entry, parentEntry) {
			break
		}
		h.nodes[pos] = parentEntry
		pos = parent
	}
	h.nodes[pos] = entry
}

func (h *minHeap) siftDown(pos int) {
	n := len(h.nodes)
	entry := h.nodes[pos]
	for {
		child := pos*2 + 1
		if child >= n {
			break
		}
		right := child + 1
		if right < n && h.less(h.nodes[right], h.nodes[child]) {
			child = right
		}
		if !h.less(h.nodes[child], entry) {
			break
		}
		h.nodes[pos] = h.nodes[child]
		pos = child
	}
	h.nodes[pos] = entry
}
