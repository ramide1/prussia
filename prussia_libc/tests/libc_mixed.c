/* Mixed C/Rust smoke test against prussia_libc ABI (manual prototypes
 * matching the ps2dev newlib header layout: opaque-pointer handles
 * passed by address-of-variable). Exercises stdio (fopen/fread/
 * fprintf/sprintf/snprintf, buffering/ftell), the pthread subset
 * (create/join with attr stack size, mutex, condvar wait/signal/
 * broadcast/timedwait, TLS), and wall-clock time (time/gmtime/
 * mktime/strftime round-trip). Built into hello-rs/assets/libctest.a
 * with the ps2dev EE gcc (see hello-rs/build.rs). */
#ifndef NULL
#define NULL ((void *)0)
#endif
typedef struct FILE FILE;
extern FILE *fopen(const char *path, const char *mode);
extern int fclose(FILE *f);
extern unsigned long fread(void *ptr, unsigned long size, unsigned long nmemb, FILE *f);
extern int fprintf(FILE *f, const char *fmt, ...);
extern int sprintf(char *s, const char *fmt, ...);
extern int snprintf(char *s, unsigned long size, const char *fmt, ...);
extern int fseek(FILE *f, long offset, int whence);
extern long ftell(FILE *f);
extern int fflush(FILE *f);
extern void *malloc(unsigned long size);
extern void free(void *ptr);
extern FILE *stdout;

typedef long long time_t;
struct timeval { time_t tv_sec; long long tv_usec; };
struct timespec { time_t tv_sec; long long tv_nsec; };
struct tm { int tm_sec, tm_min, tm_hour, tm_mday, tm_mon, tm_year, tm_wday, tm_yday, tm_isdst; };
extern time_t time(time_t *t);
extern int gettimeofday(struct timeval *tv, void *tz);
extern struct tm *gmtime(const time_t *t);
extern time_t mktime(struct tm *tm);
extern unsigned long strftime(char *s, unsigned long max, const char *fmt, const struct tm *tm);

typedef void *pthread_t;
typedef void *pthread_mutex_t;
typedef void *pthread_cond_t;
typedef void *pthread_attr_t;
typedef void *pthread_key_t;
extern int pthread_create(pthread_t *thread, const pthread_attr_t *attr, void *(*start)(void *), void *arg);
extern int pthread_join(pthread_t thread, void **retval);
extern int pthread_attr_init(pthread_attr_t *attr);
extern int pthread_attr_setstacksize(pthread_attr_t *attr, unsigned long stacksize);
extern int pthread_attr_destroy(pthread_attr_t *attr);
extern int pthread_mutex_init(pthread_mutex_t *mutex, const void *attr);
extern int pthread_mutex_lock(pthread_mutex_t *mutex);
extern int pthread_mutex_unlock(pthread_mutex_t *mutex);
extern int pthread_mutex_destroy(pthread_mutex_t *mutex);
extern int pthread_cond_init(pthread_cond_t *cond, const void *attr);
extern int pthread_cond_wait(pthread_cond_t *cond, pthread_mutex_t *mutex);
extern int pthread_cond_timedwait(pthread_cond_t *cond, pthread_mutex_t *mutex, const struct timespec *abstime);
extern int pthread_cond_signal(pthread_cond_t *cond);
extern int pthread_cond_broadcast(pthread_cond_t *cond);
extern int pthread_cond_destroy(pthread_cond_t *cond);
extern int pthread_key_create(pthread_key_t *key, void (*dtor)(void *));
extern int pthread_key_delete(pthread_key_t key);
extern int pthread_setspecific(pthread_key_t key, const void *value);
extern void *pthread_getspecific(pthread_key_t key);
extern int usleep(unsigned int usec);

static int create_thread_sz(pthread_t *thread, void *(*entry)(void *), void *arg, unsigned long stack)
{
    pthread_attr_t attr;
    int ret;
    if (pthread_attr_init(&attr) != 0)
        return -1;
    pthread_attr_setstacksize(&attr, stack);
    ret = pthread_create(thread, &attr, entry, arg);
    pthread_attr_destroy(&attr);
    return ret;
}

/* Stacks leak from the 512 KiB EE heap for the thread's lifetime
 * (see prussia_libc pthread docs), so this smoke test keeps them
 * modest: 64 KiB once (attr honoring proof), 16 KiB elsewhere. */
static int create_thread(pthread_t *thread, void *(*entry)(void *), void *arg)
{
    return create_thread_sz(thread, entry, arg, 16 * 1024);
}

static int streq(const char *a, const char *b)
{
    while (*a && *a == *b) { a++; b++; }
    return *a == *b;
}

/* --- mutex counter --- */
static pthread_mutex_t mtx;
static int counter;

static void *worker(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&mtx);
    counter += 41;
    pthread_mutex_unlock(&mtx);
    return (void *)7;
}

/* --- producer/consumer condvar --- */
#define ITEMS 10
static pthread_mutex_t box_mutex;
static pthread_cond_t box_not_empty;
static pthread_cond_t box_not_full;
static int box_value;
static int box_full;

static void *producer(void *arg)
{
    int i;
    (void)arg;
    for (i = 1; i <= ITEMS; i++) {
        pthread_mutex_lock(&box_mutex);
        while (box_full)
            pthread_cond_wait(&box_not_full, &box_mutex);
        box_value = i;
        box_full = 1;
        pthread_cond_signal(&box_not_empty);
        pthread_mutex_unlock(&box_mutex);
    }
    return NULL;
}

/* --- broadcast --- */
static pthread_mutex_t b_mutex;
static pthread_cond_t b_cond;
static int b_go;
static int b_done;

static void *b_worker(void *arg)
{
    (void)arg;
    pthread_mutex_lock(&b_mutex);
    while (!b_go)
        pthread_cond_wait(&b_cond, &b_mutex);
    b_done++;
    pthread_mutex_unlock(&b_mutex);
    return NULL;
}

/* --- TLS --- */
static pthread_key_t tls_key;
static int tls_dtor_calls;

static void tls_destructor(void *value)
{
    tls_dtor_calls++;
    free(value);
}

static void *tls_worker(void *arg)
{
    int id = (int)(long)arg;
    int *value = (int *)malloc(sizeof(int));
    int *stored;
    if (!value)
        return (void *)0;
    *value = id * 10;
    pthread_setspecific(tls_key, value);
    /* No usleep here: our DelayThread is a busy-wait, and a spinning
     * same-priority worker monopolizes the PCSX2 HLE scheduler. The
     * value check below is still meaningful without the delay. */
    stored = (int *)pthread_getspecific(tls_key);
    return (void *)(long)(stored != NULL && *stored == id * 10);
}

int libc_mixed_run(void)
{
    FILE *in;
    char buf[16];
    unsigned long n;
    pthread_t th;
    pthread_t ths[4];
    void *ret;
    int i, rc, sum, expected;
    char fbuf[128];
    const char *want = "00042|hi    |ff|3.14|1.234e-05|1234567890123|A|%";
    int flen;
    time_t t, t2;
    struct tm tmv;
    char tbuf[64];
    struct timeval tv;
    struct timespec ts;

    /* Buffered read + ftell accounting on a real file. */
    in = fopen("rom0:ROMVER", "rb");
    if (!in)
        return 1;
    n = fread(buf, 1, 4, in);
    if (n != 4)
        return 2;
    if (ftell(in) != 4)
        return 3;
    if (fseek(in, 0, 0) != 0)
        return 4;
    n = fread(buf, 1, 16, in);
    fclose(in);
    if (n < 14)
        return 5;
    buf[14] = 0;
    fprintf(stdout, "mixed ROMVER=%s n=%u\n", buf, (unsigned)n);

    /* Format engine: flags/width/precision/lengths/floats. */
    flen = snprintf(fbuf, sizeof(fbuf),
                    "%05d|%-6s|%x|%.2f|%g|%lld|%c|%%",
                    42, "hi", 255, 3.14159, 0.00001234,
                    (long long)1234567890123LL, 'A');
    if (flen < 0 || !streq(fbuf, want)) {
        fprintf(stdout, "mixed fmt got=[%s] want=[%s]\n", fbuf, want);
        return 6;
    }
    fprintf(stdout, "mixed fmt ok len=%d\n", flen);

    /* Mutex + create/join (64 KiB stacks via attr). */
    if (pthread_mutex_init(&mtx, 0) != 0)
        return 7;
    counter = 0;
    if (create_thread_sz(&th, worker, 0, 64 * 1024) != 0)
        return 8;
    if (pthread_join(th, &ret) != 0)
        return 9;
    if (!(counter == 41 && (long)ret == 7))
        return 10;
    pthread_mutex_destroy(&mtx);
    fprintf(stdout, "mixed counter=%d ret=%d\n", counter, (int)(long)ret);

    /* Condvar producer/consumer. */
    pthread_mutex_init(&box_mutex, 0);
    pthread_cond_init(&box_not_empty, 0);
    pthread_cond_init(&box_not_full, 0);
    box_full = 0;
    if (create_thread(&th, producer, 0) != 0)
        return 11;
    sum = 0;
    expected = ITEMS * (ITEMS + 1) / 2;
    for (i = 0; i < ITEMS; i++) {
        pthread_mutex_lock(&box_mutex);
        while (!box_full)
            pthread_cond_wait(&box_not_empty, &box_mutex);
        sum += box_value;
        box_full = 0;
        pthread_cond_signal(&box_not_full);
        pthread_mutex_unlock(&box_mutex);
    }
    pthread_join(th, NULL);
    if (sum != expected)
        return 12;
    fprintf(stdout, "mixed condvar sum=%d expected=%d\n", sum, expected);

    /* Timed wait with no signal: ETIMEDOUT (116), mutex reacquired. */
    pthread_mutex_lock(&box_mutex);
    ts.tv_sec = time(NULL) + 1;
    ts.tv_nsec = 0;
    rc = pthread_cond_timedwait(&box_not_empty, &box_mutex, &ts);
    pthread_mutex_unlock(&box_mutex);
    if (rc != 116)
        return 13;
    fprintf(stdout, "mixed timedwait rc=%d (ETIMEDOUT ok)\n", rc);

    pthread_cond_destroy(&box_not_empty);
    pthread_cond_destroy(&box_not_full);
    pthread_mutex_destroy(&box_mutex);

    /* Broadcast wakes all waiters. */
    pthread_mutex_init(&b_mutex, 0);
    pthread_cond_init(&b_cond, 0);
    b_go = 0;
    b_done = 0;
    for (i = 0; i < 2; i++) {
        if (create_thread(&ths[i], b_worker, 0) != 0)
            return 14;
    }
    usleep(50000);
    pthread_mutex_lock(&b_mutex);
    b_go = 1;
    pthread_cond_broadcast(&b_cond);
    pthread_mutex_unlock(&b_mutex);
    for (i = 0; i < 2; i++)
        pthread_join(ths[i], NULL);
    if (b_done != 2)
        return 15;
    pthread_cond_destroy(&b_cond);
    pthread_mutex_destroy(&b_mutex);
    fprintf(stdout, "mixed broadcast done=%d\n", b_done);

    /* Thread-specific data. */
    tls_dtor_calls = 0;
    if (pthread_key_create(&tls_key, tls_destructor) != 0)
        return 16;
    for (i = 0; i < 4; i++) {
        if (create_thread(&ths[i], tls_worker, (void *)(long)(i + 1)) != 0)
            return 17;
    }
    for (i = 0; i < 4; i++) {
        if (pthread_join(ths[i], &ret) != 0 || (long)ret != 1)
            return 18;
    }
    if (tls_dtor_calls != 4)
        return 19;
    pthread_key_delete(tls_key);
    fprintf(stdout, "mixed tls dtor_calls=%d\n", tls_dtor_calls);

    /* Wall clock: epoch round-trip through gmtime/mktime and a
     * strftime rendering. (Epoch may be the monotonic fallback on
     * PCSX2 -elf; round-trip must hold either way.) */
    t = time(NULL);
    if (gettimeofday(&tv, 0) != 0)
        return 20;
    if (tv.tv_sec < t || tv.tv_usec < 0 || tv.tv_usec >= 1000000)
        return 21;
    {
        struct tm *g = gmtime(&t);
        if (!g)
            return 22;
        tmv = *g;
    }
    t2 = mktime(&tmv);
    if (t2 != t)
        return 23;
    if (strftime(tbuf, sizeof(tbuf), "%Y-%m-%d %H:%M:%S", &tmv) == 0)
        return 24;
    fprintf(stdout, "mixed time epoch=%lld utc=%s\n", (long long)t, tbuf);

    return 0;
}
