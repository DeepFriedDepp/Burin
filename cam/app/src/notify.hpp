// Notification cards in the corner of the 3D view: info fades, warnings can
// be dismissed (until their text changes), errors stay until their condition is gone. Cards may carry fix
// buttons ("Fit stock height", "Scale model to stock").
#pragma once
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "imgui.h"

namespace z1app {

enum class NoteLevel { Info = 0, Warn = 1, Error = 2, Busy = 3 };

struct NoteAction {
    std::string label;
    std::function<void()> fn;
    std::string tooltip;
};

class Notifier {
public:
    // a passing message (fades after a few seconds)
    void info(const std::string& text, NoteLevel level = NoteLevel::Info);
    // conditions are reported every frame while they hold; begin_frame() forgets the ones not reported
    void begin_frame();
    void condition(const std::string& key, NoteLevel level, const std::string& text, std::vector<NoteAction> actions = {});
    // stacked upward from the bottom-right corner (br) of the view; returns the height used
    float draw(ImVec2 br, float width, float scale);
    bool has(const std::string& key) const { return m_conds.count(key) > 0; }
    std::vector<std::string> active_texts() const;  // for self-tests and the final report
    std::string last_info() const { return m_infos.empty() ? std::string() : m_infos.back().text; }

private:
    struct Note {
        std::string key, text;
        NoteLevel level = NoteLevel::Info;
        std::vector<NoteAction> actions;
        double t0 = 0;
    };
    std::vector<Note> m_infos;
    std::map<std::string, Note> m_conds;
    std::set<std::string> m_seen;
    std::map<std::string, std::string> m_dismissed;  // key -> text that was dismissed
    std::vector<std::function<void()>> m_run;        // actions clicked this frame (run after drawing)
};

}  // namespace z1app
