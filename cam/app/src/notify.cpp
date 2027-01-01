#include "notify.hpp"

#include <algorithm>
#include <cmath>

#include "look.hpp"
#include "ui_common.hpp"

namespace z1app {

void Notifier::info(const std::string& text, NoteLevel level) {
    if (text.empty()) return;
    if (!m_infos.empty() && m_infos.back().text == text) { m_infos.back().t0 = ImGui::GetTime(); return; }
    Note n;
    n.text = text;
    n.level = level;
    n.t0 = ImGui::GetTime();
    m_infos.push_back(n);
    if (m_infos.size() > 3) m_infos.erase(m_infos.begin());
}

void Notifier::begin_frame() { m_seen.clear(); }

void Notifier::condition(const std::string& key, NoteLevel level, const std::string& text, std::vector<NoteAction> actions) {
    m_seen.insert(key);
    auto& n = m_conds[key];
    if (n.text != text || n.level != level) n.t0 = ImGui::GetTime();
    n.key = key;
    n.level = level;
    n.text = text;
    n.actions = std::move(actions);
}

std::vector<std::string> Notifier::active_texts() const {
    std::vector<std::string> r;
    for (auto& kv : m_conds) {
        auto d = m_dismissed.find(kv.first);
        if (d == m_dismissed.end() || d->second != kv.second.text) r.push_back(kv.second.text);
    }
    for (auto& n : m_infos) r.push_back(n.text);
    return r;
}

float Notifier::draw(ImVec2 br, float width, float scale) {
    // conditions not reported this frame are gone; so is a dismissal once its text changed
    for (auto it = m_conds.begin(); it != m_conds.end();) it = m_seen.count(it->first) ? std::next(it) : m_conds.erase(it);
    for (auto it = m_dismissed.begin(); it != m_dismissed.end();) {
        auto c = m_conds.find(it->first);
        it = (c == m_conds.end() || c->second.text != it->second) ? m_dismissed.erase(it) : std::next(it);
    }
    const double now = ImGui::GetTime();
    m_infos.erase(std::remove_if(m_infos.begin(), m_infos.end(), [&](const Note& n) { return now - n.t0 > 6.0; }), m_infos.end());

    std::vector<const Note*> cards;
    for (int lv : {3, 2, 1, 0})  // busy, errors, warnings, then info
        for (auto& kv : m_conds)
            if ((int)kv.second.level == lv) {
                auto d = m_dismissed.find(kv.first);
                if (d == m_dismissed.end() || d->second != kv.second.text) cards.push_back(&kv.second);
            }
    for (auto& n : m_infos) cards.push_back(&n);
    if (cards.size() > 6) cards.resize(6);

    float y = br.y;
    const float pad = 10 * scale;
    for (size_t i = 0; i < cards.size(); ++i) {
        const Note& n = *cards[i];
        const bool is_info = n.key.empty();
        const float alpha = is_info ? (float)std::clamp((6.0 - (now - n.t0)) / 1.0, 0.0, 1.0) : 1.0f;
        ImGui::SetNextWindowBgAlpha(0.94f * alpha);
        ImGui::SetNextWindowSizeConstraints({width, 0}, {width, 400 * scale});
        const bool K = look_new();
        const float band = K ? 10 * scale : 0;  // Kerf: the edge that says what kind of card it is (never the colour alone: stripes, solid, thin)
        float rise = 0;
        if (K && motion_on()) {  // comes up from the edge it lives at
            const float u = (float)std::clamp((now - n.t0) / 0.14, 0.0, 1.0);
            rise = (1 - u) * (1 - u) * 14 * scale;
        }
        ImGui::SetNextWindowPos({br.x, y + rise}, ImGuiCond_Always, {1, 1});
        ImVec4 edge = n.level == NoteLevel::Error ? kBad : n.level == NoteLevel::Warn ? kWarn : n.level == NoteLevel::Busy ? kAccent : K ? ImGui::ColorConvertU32ToFloat4(kerf().link) : kOk;  // new look: green only for what was checked
        ImGui::PushStyleColor(ImGuiCol_Border, K ? ImGui::ColorConvertU32ToFloat4(kerf().line) : edge);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, K ? 1.0f : 1.5f * scale);
        ImGui::PushStyleVar(ImGuiStyleVar_Alpha, std::max(0.05f, alpha));
        const std::string id = "##note" + std::to_string(i) + (is_info ? "i" : n.key);
        ImGui::Begin(id.c_str(), nullptr,
                     ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                         ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);
        const Icon ic = n.level == NoteLevel::Error ? Icon::Error : n.level == NoteLevel::Warn ? Icon::Warn : n.level == NoteLevel::Busy ? Icon::Restart : Icon::Info;
        if (K) {
            ImDrawList* dl = ImGui::GetWindowDrawList();
            const ImVec2 a = ImGui::GetWindowPos(), b{a.x + ImGui::GetWindowWidth(), a.y + ImGui::GetWindowHeight()};
            if (alpha > 0.6f) drop_shadow(dl, a, b, 12, 0.30f * alpha);
            const ImVec2 e{a.x + (n.level == NoteLevel::Info ? 4 * scale : band), b.y};
            if (n.level == NoteLevel::Warn) hazard(dl, a, e, ImGui::GetColorU32(edge));
            else if (n.level == NoteLevel::Busy) {  // the coating runs down the edge while it works
                const int k = 14;
                const float ph = motion_on() ? (float)now * -0.35f : 0.0f;
                for (int q = 0; q < k; ++q)
                    dl->AddRectFilledMultiColor({a.x, a.y + (b.y - a.y) * q / k}, {e.x, a.y + (b.y - a.y) * (q + 1) / k}, coat_at(ph + q / (float)k), coat_at(ph + q / (float)k),
                                                coat_at(ph + (q + 1) / (float)k), coat_at(ph + (q + 1) / (float)k));
            } else dl->AddRectFilled(a, e, ImGui::GetColorU32(edge));
            ImGui::Indent(band);
        }
        if (K && n.level == NoteLevel::Busy) busy_ring(motion_on() ? (float)std::fmod(now * 0.7, 1.0) : 0.0f);
        else icon_inline(ic, ImGui::GetColorU32(edge));
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width - 80 * scale - band);
        ImGui::TextUnformatted(n.text.c_str());
        ImGui::PopTextWrapPos();
        if (n.level == NoteLevel::Warn || is_info) {  // errors and busy cards cannot be dismissed
            ImGui::SameLine(width - 34 * scale);
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4{0, 0, 0, 0});
            if (icon_button(("##x" + id).c_str(), Icon::Close, is_info ? "Hide" : "Hide this warning (it comes back if it changes)", false,
                            18 * scale)) {
                if (is_info) const_cast<Note&>(n).t0 = now - 100;
                else m_dismissed[n.key] = n.text;
            }
            ImGui::PopStyleColor();
        }
        if (!n.actions.empty()) {
            for (size_t k = 0; k < n.actions.size(); ++k) {
                if (k) ImGui::SameLine();
                if (ImGui::Button((n.actions[k].label + "##" + id + std::to_string(k)).c_str())) m_run.push_back(n.actions[k].fn);
                dev_rect("note:" + n.actions[k].label);
                tip(n.actions[k].tooltip.c_str());
            }
        }
        const float h = ImGui::GetWindowHeight();
        ImGui::End();
        ImGui::PopStyleVar(2);
        ImGui::PopStyleColor();
        y -= h + pad * 0.6f;
    }
    auto run = std::move(m_run);
    m_run.clear();
    for (auto& f : run) if (f) f();
    return br.y - y;
}

}  // namespace z1app
