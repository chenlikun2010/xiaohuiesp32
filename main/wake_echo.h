#pragma once

#include <string_view>

// Only used for the first transcript after an accepted wake. Cloud STT can
// deliver the local acknowledgement echo after the short audible guard ends.
// A bare 我在 can start a location sentence, so require an actual boundary.
namespace wake_echo {
using Text = std::string_view;

inline bool Take(Text& text, Text token) {
    if (text.substr(0, token.size()) != token) return false;
    text.remove_prefix(token.size());
    return true;
}

inline bool SkipSeparators(Text& text) {
    constexpr Text seps[] = {" ", "\t", "\r", "\n", ",", ".", "!", "?", "~", ":", ";",
                              "，", "。", "、", "！", "？", "：", "；", "…", "　"};
    const auto original = text.size();
    for (;;) {
        const auto before = text.size();
        for (const auto sep : seps) Take(text, sep);
        if (before == text.size()) return text.size() != original;
    }
}

inline int Names(Text& text, bool variants = false) {
    SkipSeparators(text);
    int count = 0;
    while (count < 2 && (Take(text, "小慧") || Take(text, "小惠") ||
                         Take(text, "小会") || Take(text, "小灰") ||
                         (variants && (Take(text, "小V") || Take(text, "小v") ||
                                       Take(text, "小薇") || Take(text, "小微") ||
                                       Take(text, "小辉") || Take(text, "小蕙"))))) {
        ++count;
        SkipSeparators(text);
    }
    return count;
}

inline bool WakeOnly(Text text) {
    return Names(text) > 0 && text.empty();
}

inline bool Request(Text text) {
    constexpr Text verbs[] = {"播放", "放一下", "放个", "放一首", "查一下", "帮我",
                              "请", "打开", "关闭", "给我", "讲个", "拍照", "说一下"};
    for (auto verb : verbs) if (Take(text, verb)) return true;
    return false;
}

inline Text Command(Text original, bool allow_ack_only = true) {
    auto tail = original;
    const int count = Names(tail, true);
    if (count == 1 && !tail.empty()) {
        // Truncated doubling in real ASR: 小慧小，放一下... . Preserve an
        // ordinary name such as 小慧小朋友 when it is part of a sentence.
        Text partial = tail;
        if (Take(partial, "小") &&
            (SkipSeparators(partial) || partial.empty() || Request(partial))) {
            tail = partial;
        } else if (!Request(tail)) {
            return original;
        }
    }
    // Delayed cloud transcripts may outlive the short audio/duplicate-ack
    // guard. Only an explicit wake prefix is eligible for late cleanup.
    if (!count && !allow_ack_only) return original;
    const Text after_wake = count ? tail : original;
    constexpr Text acks[] = {"我在这儿", "我在呢", "在的呢", "在呢", "在的", "我在"};
    for (auto ack : acks) {
        Text next = tail;
        if (!Take(next, ack)) continue;
        const bool boundary = SkipSeparators(next);
        if (ack == "我在" && !next.empty() &&
            !(boundary || (count > 0 && Request(next)))) return after_wake;
        if (ack == "我在这儿" && !next.empty() && !boundary) return after_wake;
        return next;
    }
    return after_wake;
}
}  // namespace wake_echo
