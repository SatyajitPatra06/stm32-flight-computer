/* The C library refers to these but nothing here uses them: the firmware has
 * no console, no C-library file access and no malloc (FreeRTOS has its own
 * heap). They fail instead of silently pretending to work. */
#include <errno.h>
#include <stddef.h>

int _close(int fd) { (void)fd; errno = ENOSYS; return -1; }
int _lseek(int fd, int off, int whence) { (void)fd; (void)off; (void)whence; errno = ENOSYS; return -1; }
int _read(int fd, char *b, int n) { (void)fd; (void)b; (void)n; errno = ENOSYS; return -1; }
int _write(int fd, const char *b, int n) { (void)fd; (void)b; (void)n; errno = ENOSYS; return -1; }
void *_sbrk(ptrdiff_t n) { (void)n; errno = ENOMEM; return (void *)-1; }
