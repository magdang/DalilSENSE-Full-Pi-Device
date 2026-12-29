/* Exercise the real queue and writer with temporary files and injected write results. */
#define main evtget_main
#include "evtget.c"
#undef main

#include <assert.h>

static int interrupt_fd = -1, fail_fd = -1;
static size_t before_failure;

ssize_t __real_write(int fd, const void *data, size_t len);

ssize_t __wrap_write(int fd, const void *data, size_t len) {
    if (fd == interrupt_fd) {
        interrupt_fd = -1;
        errno = EINTR;
        return -1;
    }
    if (fd == fail_fd && !before_failure) { errno = ENOSPC; return -1; }
    size_t limit = fd == fail_fd ? before_failure : 2;
    ssize_t n = __real_write(fd, data, len < limit ? len : limit);
    if (fd == fail_fd && n > 0) before_failure -= (size_t)n;
    return n;
}

static void expect_file(FILE *file, const char *expected) {
    char actual[256];
    size_t len = strlen(expected);
    assert(pread(fileno(file), actual, sizeof actual, 0) == (ssize_t)len);
    assert(memcmp(actual, expected, len) == 0);
}

static void check_writer(int fail_raw, int fail_csv) {
    uint8_t ring[8];
    static index_rec_t index[INDEX_CAP];
    const uint8_t first[] = "ABCD", next[] = "EF";
    writer_t w = {.raw = tmpfile(), .csv = tmpfile()};
    assert(w.raw && w.csv);
    assert(write_all(fileno(w.raw), "header", 6) == 0);
    w.raw_end = 6;
    Q.data = ring;
    Q.idx = index;
    Q.cap = sizeof ring;
    Q.head = Q.tail = 5;  /* first record straddles the end of the byte ring */
    Q.ihead = Q.itail = Q.used = Q.iused = 0;
    Q.done = 1;
    index_rec_t record = {.seq = 10, .events = 2, .first_time_us = 100, .last_time_us = 102};
    assert(queue_push(first, 4, &record) == 0);
    record.seq++;
    assert(queue_push(first, 5, &record) == 1);
    record.seq++;
    assert(queue_push(next, 2, &record) == 0);
    interrupt_fd = fileno(w.raw);
    fail_fd = fail_raw ? fileno(w.raw) : fail_csv ? fileno(w.csv) : -1;
    const char *prefix = "10,0,0,6,4,2,100,102\n11,0,0,10,0,0,-1,-1\n";
    before_failure = fail_raw ? 5 : strlen(prefix) + 3;
    writer_main(&w);
    if (fail_raw || fail_csv) {
        assert(w.error == ENOSPC && w.written == 4);
        expect_file(w.raw, "headerABCD");
        expect_file(w.csv, prefix);
    } else {
        assert(w.error == 0 && w.written == 6);
        expect_file(w.raw, "headerABCDEF");
        expect_file(w.csv, "10,0,0,6,4,2,100,102\n11,0,0,10,0,0,-1,-1\n12,0,0,10,2,2,100,102\n");
    }
    fail_fd = -1;
    assert(fclose(w.raw) == 0);
    assert(fclose(w.csv) == 0);
}

int main(void) {
    assert(sequence_gap(-1, 3) == 0);
    assert(sequence_gap(3, 7) == 3);
    assert(sequence_gap(UINT32_MAX - 1, 1) == 2);
    assert(sequence_gap(7, 0) == 0);
    check_writer(0, 0);
    check_writer(1, 0);
    check_writer(0, 1);
    puts("writer checks passed");
    return 0;
}
