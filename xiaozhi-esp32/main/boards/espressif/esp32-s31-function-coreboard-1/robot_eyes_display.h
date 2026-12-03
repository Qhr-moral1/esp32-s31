#pragma once
#include "display.h"
#include "assets/lang_config.h"
#include "robot_eyes.h"
#include <cstring>
#include <type_traits>
#include <utility>

/* Keep NoDisplay semantics (no LVGL UI), including original serial logs.
 * Accommodate both void and bool SetEmotion signatures in local checkouts. */
class RobotEyesDisplay final : public NoDisplay {
    using EmotionResult = decltype(std::declval<Display&>().SetEmotion((const char*)nullptr));
    template<class R> R SetEyeEmotion(const char* name) {
        const bool accepted = robot_eyes_set_emotion(name);
        (void)NoDisplay::SetEmotion(name);
        if constexpr (!std::is_void_v<R>) return accepted;
    }
public:
    void SetupUI() override {
        NoDisplay::SetupUI();
        robot_eyes_start();
    }
    void SetStatus(const char* status) override {
        NoDisplay::SetStatus(status);
        if (!status) return;
        if (!std::strcmp(status, Lang::Strings::STANDBY)) robot_eyes_set_state(EYES_IDLE);
        else if (!std::strcmp(status, Lang::Strings::CONNECTING)) robot_eyes_set_state(EYES_CONNECTING);
        else if (!std::strcmp(status, Lang::Strings::LISTENING)) robot_eyes_set_state(EYES_LISTENING);
        else if (!std::strcmp(status, Lang::Strings::SPEAKING)) robot_eyes_set_state(EYES_SPEAKING);
    }
    EmotionResult SetEmotion(const char* emotion) override {
        return SetEyeEmotion<EmotionResult>(emotion);
    }
    void SetChatMessage(const char* role, const char* content) override {
        NoDisplay::SetChatMessage(role, content);
        if (role && content && *content && !std::strcmp(role,"user"))
            robot_eyes_mark_thinking();
    }
};
