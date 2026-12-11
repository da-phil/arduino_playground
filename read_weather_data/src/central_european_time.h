#ifndef ARDUINO_PLAYGROUND_CENTRAL_EUROPEAN_TIME_H
#define ARDUINO_PLAYGROUND_CENTRAL_EUROPEAN_TIME_H

#include <cstdint>

// Converts UTC Unix epoch timestamps into Central European Time: CET (UTC+1) in winter and
// CEST (UTC+2) in summer, switching according to the EU rule on the last Sunday of March and of
// October at 01:00 UTC each. The calendar math is plain integer arithmetic, so it runs the same on
// the board and in the host tests.
namespace cet
{

struct DateTime
{
    uint32_t year;
    uint32_t month;
    uint32_t day;
    uint32_t hour;
    uint32_t minute;
    uint32_t second;
    bool is_summer_time;
};

constexpr uint32_t SECONDS_PER_DAY{24U * 60U * 60U};

// Days since 1970-01-01 of a date from 1970 on, see
// https://howardhinnant.github.io/date_algorithms.html#days_from_civil
inline uint32_t daysFromCivil(uint32_t year, const uint32_t month, const uint32_t day)
{
    year -= (month <= 2U) ? 1U : 0U;
    const uint32_t era = year / 400U;
    const uint32_t year_of_era = year - era * 400U;
    const uint32_t day_of_year = (153U * ((month > 2U) ? month - 3U : month + 9U) + 2U) / 5U + day - 1U;
    const uint32_t day_of_era = year_of_era * 365U + year_of_era / 4U - year_of_era / 100U + day_of_year;
    return era * 146097U + day_of_era - 719468U;
}

// Inverse of daysFromCivil(), see https://howardhinnant.github.io/date_algorithms.html#civil_from_days
inline void civilFromDays(const uint32_t days, uint32_t &year, uint32_t &month, uint32_t &day)
{
    const uint32_t shifted_days = days + 719468U;
    const uint32_t era = shifted_days / 146097U;
    const uint32_t day_of_era = shifted_days - era * 146097U;
    const uint32_t year_of_era =
        (day_of_era - day_of_era / 1460U + day_of_era / 36524U - day_of_era / 146096U) / 365U;
    const uint32_t day_of_year = day_of_era - (365U * year_of_era + year_of_era / 4U - year_of_era / 100U);
    const uint32_t month_shifted = (5U * day_of_year + 2U) / 153U;
    day = day_of_year - (153U * month_shifted + 2U) / 5U + 1U;
    month = (month_shifted < 10U) ? month_shifted + 3U : month_shifted - 9U;
    year = year_of_era + era * 400U + ((month <= 2U) ? 1U : 0U);
}

// UTC epoch of 01:00 UTC on the last Sunday of a month with 31 days (March or October)
inline uint32_t lastSundayAt0100Utc(const uint32_t year, const uint32_t month)
{
    const uint32_t last_day = daysFromCivil(year, month, 31U);
    const uint32_t weekday = (last_day + 4U) % 7U; // 0 = Sunday, 1970-01-01 was a Thursday
    return (last_day - weekday) * SECONDS_PER_DAY + 3600U;
}

inline bool isSummerTime(const uint32_t utc_epoch_s)
{
    uint32_t year{}, month{}, day{};
    civilFromDays(utc_epoch_s / SECONDS_PER_DAY, year, month, day);
    return (utc_epoch_s >= lastSundayAt0100Utc(year, 3U)) && (utc_epoch_s < lastSundayAt0100Utc(year, 10U));
}

inline DateTime fromUtc(const uint32_t utc_epoch_s)
{
    DateTime local{};
    local.is_summer_time = isSummerTime(utc_epoch_s);
    const uint32_t local_epoch_s = utc_epoch_s + (local.is_summer_time ? 2U : 1U) * 3600U;

    civilFromDays(local_epoch_s / SECONDS_PER_DAY, local.year, local.month, local.day);
    const uint32_t second_of_day = local_epoch_s % SECONDS_PER_DAY;
    local.hour = second_of_day / 3600U;
    local.minute = (second_of_day / 60U) % 60U;
    local.second = second_of_day % 60U;
    return local;
}

} // namespace cet

#endif // ARDUINO_PLAYGROUND_CENTRAL_EUROPEAN_TIME_H
