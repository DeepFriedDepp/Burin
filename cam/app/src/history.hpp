// Undo / redo of project snapshots with action names: "Undo: Rotate model".
// Each entry keeps the whole ProjectState from before (undo stack) or after (redo stack) the action.
#pragma once
#include <deque>
#include <string>
#include <utility>

#include "app_state.hpp"

namespace z1app {

class History {
public:
    size_t limit = 200;  // WO: at least 100 steps

    void clear() { m_undo.clear(); m_redo.clear(); }
    // `before` = the state before the action called `label`
    void push(const std::string& label, ProjectState before) {
        m_undo.push_back({label, std::move(before)});
        while (m_undo.size() > limit) m_undo.pop_front();
        m_redo.clear();
    }
    bool can_undo() const { return !m_undo.empty(); }
    bool can_redo() const { return !m_redo.empty(); }
    const std::string& undo_label() const { return m_undo.back().first; }
    const std::string& redo_label() const { return m_redo.back().first; }
    size_t undo_size() const { return m_undo.size(); }
    // returns the state to restore; `current` is kept for the opposite direction
    ProjectState undo(ProjectState current, std::string* label = nullptr) {
        auto e = std::move(m_undo.back());
        m_undo.pop_back();
        if (label) *label = e.first;
        m_redo.push_back({e.first, std::move(current)});
        return std::move(e.second);
    }
    ProjectState redo(ProjectState current, std::string* label = nullptr) {
        auto e = std::move(m_redo.back());
        m_redo.pop_back();
        if (label) *label = e.first;
        m_undo.push_back({e.first, std::move(current)});
        return std::move(e.second);
    }

private:
    std::deque<std::pair<std::string, ProjectState>> m_undo, m_redo;
};

// A short name for what changed between two states ("Rotate model", "Change stock", ...).
std::string describe_change(const ProjectState& a, const ProjectState& b);

}  // namespace z1app
