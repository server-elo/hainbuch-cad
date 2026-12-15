//! Dedicated CAD Selection Engine:
//! Supports Single Select, Ctrl+Multi-Select, Shift-Add, Window (enclosed) & Crossing (touching)
//! Marquee selection, and Selection Filters (All, Faces, Edges, Body).

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SelectionFilter {
    All,
    FacesOnly,
    EdgesOnly,
    PlanesOnly,
    Body,
}

impl SelectionFilter {
    pub fn label_de(self) -> &'static str {
        match self {
            SelectionFilter::All => "Alle",
            SelectionFilter::FacesOnly => "Flaechen",
            SelectionFilter::EdgesOnly => "Kanten",
            SelectionFilter::PlanesOnly => "Ebenen",
            SelectionFilter::Body => "Koerper",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MarqueeMode {
    /// Left-to-right drag (SolidWorks Blue): entity must be completely inside the box.
    Window,
    /// Right-to-left drag (SolidWorks Green): any entity intersecting the box is selected.
    Crossing,
}

#[derive(Debug, Clone, Default)]
pub struct SelectionEngine {
    pub filter: SelectionFilter,
    pub hover_face: u32,
    pub hover_edge: u32,
    pub selected_faces: Vec<u32>,
    pub selected_edges: Vec<u32>,
    pub body_selected: bool,
}

impl Default for SelectionFilter {
    fn default() -> Self {
        SelectionFilter::All
    }
}

impl SelectionEngine {
    pub fn clear(&mut self) {
        self.selected_faces.clear();
        self.selected_edges.clear();
        self.body_selected = false;
    }

    pub fn primary_face(&self) -> u32 {
        self.selected_faces.last().copied().unwrap_or(0)
    }

    pub fn primary_edge(&self) -> u32 {
        self.selected_edges.last().copied().unwrap_or(0)
    }

    pub fn total_count(&self) -> usize {
        self.selected_faces.len() + self.selected_edges.len() + usize::from(self.body_selected)
    }

    /// Handles a single 3D click respecting `SelectionFilter`, `ctrl` (toggle multi-select),
    /// and `shift` (additive multi-select).
    pub fn apply_click(
        &mut self,
        hit_face: Option<u32>,
        hit_edge: Option<u32>,
        ctrl: bool,
        shift: bool,
        prefer_edges: bool,
    ) {
        if hit_face.is_none() && hit_edge.is_none() {
            if !ctrl && !shift {
                self.clear();
            }
            return;
        }

        match self.filter {
            SelectionFilter::Body => {
                if ctrl {
                    self.body_selected = !self.body_selected;
                } else {
                    self.clear();
                    self.body_selected = true;
                }
            }
            SelectionFilter::FacesOnly => {
                if let Some(fid) = hit_face {
                    self.select_face(fid, ctrl, shift);
                } else if !ctrl && !shift {
                    self.clear();
                }
            }
            SelectionFilter::EdgesOnly => {
                if let Some(eid) = hit_edge {
                    self.select_edge(eid, ctrl, shift);
                } else if !ctrl && !shift {
                    self.clear();
                }
            }
            SelectionFilter::PlanesOnly => {
                if !ctrl && !shift {
                    self.clear();
                }
            }
            SelectionFilter::All => {
                if prefer_edges {
                    if let Some(eid) = hit_edge {
                        self.select_edge(eid, ctrl, shift);
                        return;
                    }
                    if let Some(fid) = hit_face {
                        self.select_face(fid, ctrl, shift);
                    }
                } else if let Some(eid) = hit_edge {
                    // Edge click takes priority when cursor is directly on a B-Rep edge
                    self.select_edge(eid, ctrl, shift);
                } else if let Some(fid) = hit_face {
                    self.select_face(fid, ctrl, shift);
                }
            }
        }
    }

    fn select_face(&mut self, fid: u32, ctrl: bool, shift: bool) {
        if fid == 0 {
            return;
        }
        if ctrl {
            if let Some(pos) = self.selected_faces.iter().position(|&id| id == fid) {
                self.selected_faces.remove(pos);
            } else {
                self.selected_faces.push(fid);
            }
        } else if shift {
            if !self.selected_faces.contains(&fid) {
                self.selected_faces.push(fid);
            }
        } else {
            self.clear();
            self.selected_faces.push(fid);
        }
    }

    fn select_edge(&mut self, eid: u32, ctrl: bool, shift: bool) {
        if eid == 0 {
            return;
        }
        if ctrl {
            if let Some(pos) = self.selected_edges.iter().position(|&id| id == eid) {
                self.selected_edges.remove(pos);
            } else {
                self.selected_edges.push(eid);
            }
        } else if shift {
            if !self.selected_edges.contains(&eid) {
                self.selected_edges.push(eid);
            }
        } else {
            self.clear();
            self.selected_edges.push(eid);
        }
    }

    /// Applies results of a Window / Crossing marquee box selection.
    pub fn apply_marquee(&mut self, faces: Vec<u32>, edges: Vec<u32>, additive: bool) {
        if !additive {
            self.clear();
        }
        let has_any = !faces.is_empty() || !edges.is_empty();
        if matches!(self.filter, SelectionFilter::All | SelectionFilter::FacesOnly) {
            for f in faces {
                if f != 0 && !self.selected_faces.contains(&f) {
                    self.selected_faces.push(f);
                }
            }
        }
        if matches!(self.filter, SelectionFilter::All | SelectionFilter::EdgesOnly) {
            for e in edges {
                if e != 0 && !self.selected_edges.contains(&e) {
                    self.selected_edges.push(e);
                }
            }
        }
        if self.filter == SelectionFilter::Body && has_any {
            self.body_selected = true;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selection_engine_handles_single_ctrl_shift_filter_and_marquee() {
        let mut sel = SelectionEngine::default();
        sel.apply_click(Some(3), None, false, false, false);
        assert_eq!(sel.selected_faces, vec![3]);

        // Ctrl+click adds second face and toggles off first
        sel.apply_click(Some(7), None, true, false, false);
        assert_eq!(sel.selected_faces, vec![3, 7]);
        sel.apply_click(Some(3), None, true, false, false);
        assert_eq!(sel.selected_faces, vec![7]);

        // Shift+click adds edge without dropping face
        sel.apply_click(Some(7), Some(12), false, true, true);
        assert_eq!(sel.selected_faces, vec![7]);
        assert_eq!(sel.selected_edges, vec![12]);

        // Filter FacesOnly ignores edge-only hits and filters marquee
        sel.filter = SelectionFilter::FacesOnly;
        sel.apply_marquee(vec![1, 2], vec![9, 10], false);
        assert_eq!(sel.selected_faces, vec![1, 2]);
        assert!(sel.selected_edges.is_empty());
    }
}
