/* Mixed C/Rust smoke test against prussia_libc ABI (manual prototypes). */
typedef struct FILE FILE;
extern FILE *fopen(const char *path, const char *mode);
extern int fclose(FILE *f);
extern unsigned long fread(void *ptr, unsigned long size, unsigned long nmemb, FILE *f);
extern int fprintf(FILE *f, const char *fmt, ...);
extern FILE *stdout;
typedef void *pthread_t;
typedef void *pthread_mutex_t;
extern int pthread_create(pthread_t *thread, const void *attr, void *(*start)(void *), void *arg);
extern int pthread_join(pthread_t thread, void **retval);
extern int pthread_mutex_init(pthread_mutex_t *mutex, const void *attr);
extern int pthread_mutex_lock(pthread_mutex_t mutex);
extern int pthread_mutex_unlock(pthread_mutex_t mutex);
extern int pthread_mutex_destroy(pthread_mutex_t *mutex);

static pthread_mutex_t mtx;
static int counter;

static void *worker(void *arg)
{
    (void)arg;
    pthread_mutex_lock(mtx);
    counter += 41;
    pthread_mutex_unlock(mtx);
    return (void *)7;
}

int libc_mixed_run(void)
{
    FILE *in;
    char buf[16];
    unsigned long n;
    pthread_t th;
    void *ret;

    in = fopen("rom0:ROMVER", "rb");
    if (!in)
        return 1;
    n = fread(buf, 1, 16, in);
    fclose(in);
    if (n < 14)
        return 2;
    buf[14] = 0;
    fprintf(stdout, "mixed ROMVER=%s n=%u\n", buf, (unsigned)n);

    if (pthread_mutex_init(&mtx, 0) != 0)
        return 3;
    if (pthread_create(&th, 0, worker, 0) != 0)
        return 4;
    if (pthread_join(th, &ret) != 0)
        return 5;
    pthread_mutex_destroy(&mtx);
    fprintf(stdout, "mixed counter=%d ret=%d\n", counter, (int)(long)ret);
    return (counter == 41 && (long)ret == 7) ? 0 : 6;
}
