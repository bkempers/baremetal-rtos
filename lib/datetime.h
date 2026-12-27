#ifndef DATETIME_H
#define DATETIME_H

struct datetime_t {
    int sec; // seconds 0-59
    int min; // minutes 0-59
    int hour; // hours 0-23
    int day; // days 1-31
    int mon; // months 1-12
    int year; // year - 1900
    int wday; // day of the week 1(Monday)-7
    int yday; // day of the year 0-359
};

#endif // DATETIME_H
