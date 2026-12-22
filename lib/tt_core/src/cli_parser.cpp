/**
 * @file cli_parser.cpp
 * @brief Zero-heap ASCII command parser targeting `tt::CommandBus`.
 */

#include "cli_parser.h"

#include <cstdint>

namespace tt {

namespace {

char toLowerAscii(char ch) noexcept {
    if ((ch >= 'A') && (ch <= 'Z')) {
        return static_cast<char>(ch + ('a' - 'A'));
    }
    return ch;
}

bool equalsIgnoreCase(std::string_view lhs, std::string_view rhs) noexcept {
    if (lhs.size() != rhs.size()) {
        return false;
    }
    for (std::size_t i = 0U; i < lhs.size(); ++i) {
        if (toLowerAscii(lhs[i]) != toLowerAscii(rhs[i])) {
            return false;
        }
    }
    return true;
}

bool isWhitespace(char ch) noexcept {
    return (ch == ' ') || (ch == '\t');
}

bool nextToken(std::string_view& remaining, std::string_view& outToken) noexcept {
    std::size_t start = 0U;
    while ((start < remaining.size()) && isWhitespace(remaining[start])) {
        ++start;
    }
    if (start >= remaining.size()) {
        remaining = std::string_view{};
        outToken = std::string_view{};
        return false;
    }
    std::size_t end = start;
    while ((end < remaining.size()) && !isWhitespace(remaining[end])) {
        ++end;
    }
    const char* data = remaining.data();
    const std::size_t totalLen = remaining.size();
    outToken = std::string_view(data + start, end - start);
    remaining = std::string_view(data + end, totalLen - end);
    return true;
}

bool hasTrailingToken(std::string_view remaining) noexcept {
    std::string_view extra{};
    return nextToken(remaining, extra);
}

bool parseInt32(std::string_view token, int32_t& outValue) noexcept {
    if (token.empty()) {
        return false;
    }
    std::size_t idx = 0U;
    bool isNegative = false;
    if (token[0] == '-') {
        isNegative = true;
        idx = 1U;
    } else if (token[0] == '+') {
        idx = 1U;
    }
    if (idx >= token.size()) {
        return false;
    }

    int64_t accum = 0;
    for (; idx < token.size(); ++idx) {
        const char ch = token[idx];
        if ((ch < '0') || (ch > '9')) {
            return false;
        }
        accum = (accum * 10) + static_cast<int64_t>(ch - '0');
        if (accum > 2147483648LL) {
            return false;
        }
    }

    if (isNegative) {
        accum = -accum;
        if (accum < -2147483648LL) {
            return false;
        }
    } else if (accum > 2147483647LL) {
        return false;
    }

    outValue = static_cast<int32_t>(accum);
    return true;
}

bool parseAxisName(std::string_view token, uint8_t& outAxisIndex) noexcept {
    if (equalsIgnoreCase(token, "feed")) {
        outAxisIndex = static_cast<uint8_t>(AxisId::Feed);
        return true;
    }
    if (equalsIgnoreCase(token, "pan")) {
        outAxisIndex = static_cast<uint8_t>(AxisId::Pan);
        return true;
    }
    if (equalsIgnoreCase(token, "tilt")) {
        outAxisIndex = static_cast<uint8_t>(AxisId::Tilt);
        return true;
    }
    if (equalsIgnoreCase(token, "roll")) {
        outAxisIndex = static_cast<uint8_t>(AxisId::Roll);
        return true;
    }
    return false;
}

bool parseEscTarget(std::string_view token, uint8_t& outTarget) noexcept {
    if (equalsIgnoreCase(token, "top")) {
        outTarget = 0U;
        return true;
    }
    if (equalsIgnoreCase(token, "bot")) {
        outTarget = 1U;
        return true;
    }
    if (equalsIgnoreCase(token, "both")) {
        outTarget = 2U;
        return true;
    }
    return false;
}

bool parseDiagTopic(std::string_view token, int16_t& outTopic) noexcept {
    if (equalsIgnoreCase(token, "mem")) {
        outTopic = 0;
        return true;
    }
    if (equalsIgnoreCase(token, "timing")) {
        outTopic = 1;
        return true;
    }
    if (equalsIgnoreCase(token, "i2c")) {
        outTopic = 2;
        return true;
    }
    if (equalsIgnoreCase(token, "cal")) {
        outTopic = 3;
        return true;
    }
    return false;
}

CliParser::FeedResult dispatch(CommandBus& bus, const Command& cmd) noexcept {
    const ErrorCode err = bus.post(cmd);
    if (err == ErrorCode::Ok) {
        return CliParser::FeedResult::Dispatched;
    }
    if (err == ErrorCode::QueueFull) {
        return CliParser::FeedResult::QueueFull;
    }
    return CliParser::FeedResult::SyntaxError;
}

} // namespace

void CliParser::reset() noexcept {
    lineLen_ = 0U;
    isOverflowed_ = false;
}

CliParser::FeedResult CliParser::pushChar(char ch, uint32_t nowMs, CommandBus& bus) noexcept {
    if ((ch == '\r') || (ch == '\n')) {
        if (isOverflowed_) {
            reset();
            return FeedResult::RangeError;
        }
        const std::string_view view(lineBuf_.data(), lineLen_);
        const FeedResult result = parseLine(view, nowMs, bus);
        reset();
        return result;
    }

    if ((ch == '\b') || (ch == 0x7F)) {
        if (!isOverflowed_ && (lineLen_ > 0U)) {
            --lineLen_;
        }
        return FeedResult::Buffering;
    }

    if ((ch < 0x20) || (ch > 0x7E)) {
        return FeedResult::Buffering;
    }

    if (lineLen_ < (MAX_LINE_LEN - 1U)) {
        lineBuf_[lineLen_] = ch;
        ++lineLen_;
    } else {
        isOverflowed_ = true;
    }
    return FeedResult::Buffering;
}

CliParser::FeedResult CliParser::parseLine(
    std::string_view line,
    uint32_t nowMs,
    CommandBus& bus) noexcept {
    std::string_view remaining = line;
    std::string_view verb{};
    if (!nextToken(remaining, verb)) {
        return FeedResult::EmptyLine;
    }

    Command cmd{};
    cmd.source = CommandSource::SerialCli;
    cmd.timestampMs = nowMs;

    if (equalsIgnoreCase(verb, "estop") || (verb == "!")) {
        if (hasTrailingToken(remaining)) {
            return FeedResult::SyntaxError;
        }
        cmd.type = CommandType::EmergencyStop;
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "clear")) {
        if (hasTrailingToken(remaining)) {
            return FeedResult::SyntaxError;
        }
        cmd.type = CommandType::ClearFault;
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "start")) {
        if (hasTrailingToken(remaining)) {
            return FeedResult::SyntaxError;
        }
        cmd.type = CommandType::StartDrill;
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "pause")) {
        if (hasTrailingToken(remaining)) {
            return FeedResult::SyntaxError;
        }
        cmd.type = CommandType::PauseDrill;
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "resume")) {
        if (hasTrailingToken(remaining)) {
            return FeedResult::SyntaxError;
        }
        cmd.type = CommandType::ResumeDrill;
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "stop")) {
        if (hasTrailingToken(remaining)) {
            return FeedResult::SyntaxError;
        }
        cmd.type = CommandType::StopDrill;
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "dryrun")) {
        std::string_view tok{};
        int32_t val = 0;
        if (!nextToken(remaining, tok) || hasTrailingToken(remaining) || !parseInt32(tok, val)) {
            return FeedResult::SyntaxError;
        }
        if ((val < 0) || (val > 1)) {
            return FeedResult::RangeError;
        }
        cmd.type = CommandType::SetDryRun;
        cmd.arg0 = static_cast<int16_t>(val);
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "bpm")) {
        std::string_view tok{};
        int32_t val = 0;
        if (!nextToken(remaining, tok) || hasTrailingToken(remaining) || !parseInt32(tok, val)) {
            return FeedResult::SyntaxError;
        }
        if ((val < 25) || (val > 100)) {
            return FeedResult::RangeError;
        }
        cmd.type = CommandType::SetCadenceBpm;
        cmd.arg0 = static_cast<int16_t>(val);
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "spin")) {
        std::string_view tokMode{};
        int32_t mode = 0;
        if (!nextToken(remaining, tokMode) || !parseInt32(tokMode, mode)) {
            return FeedResult::SyntaxError;
        }
        int32_t intensity = 2;
        std::string_view tokIntensity{};
        if (nextToken(remaining, tokIntensity)) {
            if (!parseInt32(tokIntensity, intensity) || hasTrailingToken(remaining)) {
                return FeedResult::SyntaxError;
            }
        }
        if ((mode < 0) || (mode >= static_cast<int32_t>(SpinMode::Count)) ||
            (intensity < 0) || (intensity > 3)) {
            return FeedResult::RangeError;
        }
        cmd.type = CommandType::SetSpinMode;
        cmd.arg0 = static_cast<int16_t>(mode);
        cmd.arg1 = static_cast<int16_t>(intensity);
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "speed")) {
        std::string_view tok{};
        int32_t tier = 0;
        if (!nextToken(remaining, tok) || hasTrailingToken(remaining) || !parseInt32(tok, tier)) {
            return FeedResult::SyntaxError;
        }
        if ((tier < 0) || (tier >= static_cast<int32_t>(SpeedTier::Count))) {
            return FeedResult::RangeError;
        }
        cmd.type = CommandType::SetSpeedTier;
        cmd.arg0 = static_cast<int16_t>(tier);
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "drill")) {
        std::string_view tokMode{};
        int32_t mode = 0;
        if (!nextToken(remaining, tokMode) || !parseInt32(tokMode, mode)) {
            return FeedResult::SyntaxError;
        }
        int32_t subArg = 0;
        std::string_view tokSub{};
        if (nextToken(remaining, tokSub)) {
            if (!parseInt32(tokSub, subArg) || hasTrailingToken(remaining)) {
                return FeedResult::SyntaxError;
            }
        }
        if ((mode < 0) || (mode >= static_cast<int32_t>(DrillMode::Count)) ||
            (subArg < 0) || (subArg > 31)) {
            return FeedResult::RangeError;
        }
        cmd.type = CommandType::SetDrillMode;
        cmd.arg0 = static_cast<int16_t>(mode);
        cmd.arg1 = static_cast<int16_t>(subArg);
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "esc")) {
        std::string_view tokTarget{};
        std::string_view tokPct{};
        uint8_t target = 0U;
        int32_t pct = 0;
        if (!nextToken(remaining, tokTarget) ||
            !nextToken(remaining, tokPct) ||
            hasTrailingToken(remaining) ||
            !parseEscTarget(tokTarget, target) ||
            !parseInt32(tokPct, pct)) {
            return FeedResult::SyntaxError;
        }
        if ((pct < -100) || (pct > 100)) {
            return FeedResult::RangeError;
        }
        cmd.type = CommandType::ManualSetEscPct;
        cmd.targetIndex = target;
        cmd.arg0 = static_cast<int16_t>(pct);
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "diag")) {
        std::string_view tokTopic{};
        int16_t topic = 0;
        if (!nextToken(remaining, tokTopic) ||
            hasTrailingToken(remaining) ||
            !parseDiagTopic(tokTopic, topic)) {
            return FeedResult::SyntaxError;
        }
        cmd.type = CommandType::RequestDiagnostics;
        cmd.arg0 = topic;
        return dispatch(bus, cmd);
    }

    if (equalsIgnoreCase(verb, "cal")) {
        std::string_view sub{};
        if (!nextToken(remaining, sub)) {
            return FeedResult::SyntaxError;
        }
        if (equalsIgnoreCase(sub, "save")) {
            if (hasTrailingToken(remaining)) {
                return FeedResult::SyntaxError;
            }
            cmd.type = CommandType::CalibrateCommit;
            return dispatch(bus, cmd);
        }
        if (equalsIgnoreCase(sub, "reset")) {
            if (hasTrailingToken(remaining)) {
                return FeedResult::SyntaxError;
            }
            cmd.type = CommandType::CalibrateReset;
            return dispatch(bus, cmd);
        }

        CommandType calType = CommandType::None;
        if (equalsIgnoreCase(sub, "jog")) {
            calType = CommandType::ManualJogAxis;
        } else if (equalsIgnoreCase(sub, "setmin")) {
            calType = CommandType::CalibrateSetMin;
        } else if (equalsIgnoreCase(sub, "setcenter")) {
            calType = CommandType::CalibrateSetCenter;
        } else if (equalsIgnoreCase(sub, "setmax")) {
            calType = CommandType::CalibrateSetMax;
        } else {
            return FeedResult::SyntaxError;
        }

        std::string_view tokAxis{};
        std::string_view tokUs{};
        uint8_t axisIdx = 0U;
        int32_t pulseUs = 0;
        if (!nextToken(remaining, tokAxis) ||
            !nextToken(remaining, tokUs) ||
            hasTrailingToken(remaining) ||
            !parseAxisName(tokAxis, axisIdx) ||
            !parseInt32(tokUs, pulseUs)) {
            return FeedResult::SyntaxError;
        }
        if ((pulseUs < 600) || (pulseUs > 2400)) {
            return FeedResult::RangeError;
        }

        cmd.type = calType;
        cmd.targetIndex = axisIdx;
        cmd.arg0 = static_cast<int16_t>(pulseUs);
        return dispatch(bus, cmd);
    }

    return FeedResult::SyntaxError;
}

} // namespace tt
