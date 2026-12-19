//! Snapshot-based Undo/Redo history for [`crate::PartDocument`].

use crate::PartDocument;

#[derive(Debug, Default)]
pub struct UndoHistory {
    undo_stack: Vec<PartDocument>,
    redo_stack: Vec<PartDocument>,
}

impl UndoHistory {
    pub fn push(&mut self, snapshot: PartDocument) {
        self.undo_stack.push(snapshot);
        if self.undo_stack.len() > 50 {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    pub fn undo(&mut self, current: PartDocument) -> Option<PartDocument> {
        let prev = self.undo_stack.pop()?;
        self.redo_stack.push(current);
        Some(prev)
    }

    pub fn redo(&mut self, current: PartDocument) -> Option<PartDocument> {
        let next = self.redo_stack.pop()?;
        self.undo_stack.push(current);
        Some(next)
    }

    pub fn can_undo(&self) -> bool {
        !self.undo_stack.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo_stack.is_empty()
    }
}
