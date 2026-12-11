#include "../src/central_european_time.h"

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"

namespace
{

void checkDateTime(const cet::DateTime &actual, const cet::DateTime &expected)
{
    CHECK(actual.year == expected.year);
    CHECK(actual.month == expected.month);
    CHECK(actual.day == expected.day);
    CHECK(actual.hour == expected.hour);
    CHECK(actual.minute == expected.minute);
    CHECK(actual.second == expected.second);
    CHECK(actual.is_summer_time == expected.is_summer_time);
}

} // namespace

TEST_CASE("Winter time is UTC+1")
{
    // 2026-12-11 15:05:03 UTC
    checkDateTime(cet::fromUtc(1797001503U), {2026U, 12U, 11U, 16U, 5U, 3U, false});
}

TEST_CASE("Summer time is UTC+2")
{
    // 2026-07-01 22:00:00 UTC, also crosses midnight
    checkDateTime(cet::fromUtc(1782943200U), {2026U, 7U, 2U, 0U, 0U, 0U, true});
}

TEST_CASE("Summer time starts on the last Sunday of March at 01:00 UTC")
{
    // 2026-03-29: 01:59:59 CET is followed by 03:00:00 CEST
    checkDateTime(cet::fromUtc(1774745999U), {2026U, 3U, 29U, 1U, 59U, 59U, false});
    checkDateTime(cet::fromUtc(1774746000U), {2026U, 3U, 29U, 3U, 0U, 0U, true});
    // 2024-03-31, a leap year
    CHECK_FALSE(cet::isSummerTime(1711846800U - 1U));
    CHECK(cet::isSummerTime(1711846800U));
}

TEST_CASE("Summer time ends on the last Sunday of October at 01:00 UTC")
{
    // 2026-10-25: 02:59:59 CEST is followed by 02:00:00 CET
    checkDateTime(cet::fromUtc(1792889999U), {2026U, 10U, 25U, 2U, 59U, 59U, true});
    checkDateTime(cet::fromUtc(1792890000U), {2026U, 10U, 25U, 2U, 0U, 0U, false});
    // 2024-10-27, a leap year
    CHECK(cet::isSummerTime(1729990800U - 1U));
    CHECK_FALSE(cet::isSummerTime(1729990800U));
}

TEST_CASE("Day, month and year roll over")
{
    // 2026-12-31 23:30:00 UTC
    checkDateTime(cet::fromUtc(1798759800U), {2027U, 1U, 1U, 0U, 30U, 0U, false});
    // 2024-02-29 23:30:00 UTC, leap day
    checkDateTime(cet::fromUtc(1709249400U), {2024U, 3U, 1U, 0U, 30U, 0U, false});
}

TEST_CASE("Days since epoch round trip")
{
    for (uint32_t days = 0U; days < 50000U; ++days)
    {
        uint32_t year{}, month{}, day{};
        cet::civilFromDays(days, year, month, day);
        REQUIRE(cet::daysFromCivil(year, month, day) == days);
    }
    CHECK(cet::daysFromCivil(1970U, 1U, 1U) == 0U);
    CHECK(cet::daysFromCivil(2000U, 3U, 1U) == 11017U);
}
