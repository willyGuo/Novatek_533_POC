#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "config_file.h"
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#ifdef _WIN32
#include <io.h>
#include <direct.h>
#include <windows.h>
#define fsync _commit
#define fileno _fileno
#endif

static int replace_file(const char *source,const char *target)
{
#ifdef _WIN32
    return MoveFileExA(source,target,MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH)?0:-1;
#else
    return rename(source,target);
#endif
}
static int parent_path(const char *path,char *parent,size_t capacity)
{
    const char *slash=strrchr(path,'/');
    size_t size=slash?(size_t)(slash-path):0;
    if (!size || size>=capacity) return -1;
    memcpy(parent,path,size);parent[size]=0;return 0;
}
int config_file_sync(FILE *stream)
{ return fflush(stream) || fsync(fileno(stream)) ? -1 : 0; }
FILE *config_file_stage(const char *target,char *temporary,size_t capacity)
{
    char parent[512]; int fd;
    struct stat info;
    if (parent_path(target,parent,sizeof(parent))) return NULL;
#ifdef _WIN32
    if (_mkdir(parent) && (stat(parent,&info) || !(info.st_mode&_S_IFDIR))) return NULL;
#else
    if (mkdir(parent,0755) && (stat(parent,&info) || !S_ISDIR(info.st_mode))) return NULL;
#endif
    int n=snprintf(temporary,capacity,"%s.upload.XXXXXX",target);
    if (n<0 || (size_t)n>=capacity) return NULL;
#ifdef _WIN32
    if (_mktemp_s(temporary,capacity)) return NULL;
    fd=_open(temporary,_O_RDWR|_O_CREAT|_O_EXCL|_O_BINARY,_S_IREAD|_S_IWRITE);
#else
    fd=mkstemp(temporary);
#endif
    if (fd<0) return NULL;
#ifndef _WIN32
    /* Preserve readable CFG permissions for the ISP loader after the atomic rename. */
    mode_t mode=0644;
    if (!stat(target,&info)) mode=info.st_mode&0666;
    if (fchmod(fd,mode)) { close(fd);remove(temporary);return NULL; }
#endif
    FILE *stream=fdopen(fd,"wb");
    if (!stream) { close(fd);remove(temporary); }
    return stream;
}
static int copy_stream(FILE *input, FILE *output)
{
    unsigned char buffer[8192];
    size_t size;
    while ((size = fread(buffer, 1, sizeof(buffer), input)) != 0) {
        if (fwrite(buffer, 1, size, output) != size)
            return -1;
    }
    return ferror(input) ? -1 : 0;
}
int config_file_commit(const char *temporary,const char *target)
{
    char backup[512],pending[512],parent[512];
    FILE *input=NULL,*output=NULL;
    int ret=-1;
    if (parent_path(target,parent,sizeof(parent))) return -1;
    int n=snprintf(backup,sizeof(backup),"%s.bak",target);
    int m=snprintf(pending,sizeof(pending),"%s.bak.new",target);
    if (n<0 || (size_t)n>=sizeof(backup) || m<0 || (size_t)m>=sizeof(pending)) return -1;
    input=fopen(target,"rb");
    if (!input && errno!=ENOENT) goto done;
    if (input) {
        output=fopen(pending,"wb");
        if (!output) goto done;
        if (copy_stream(input,output)) goto done;
        if (fclose(input)) { input=NULL; goto done; } input=NULL;
        if (config_file_sync(output)) goto done;
        if (fclose(output)) { output=NULL; goto done; } output=NULL;
        if (replace_file(pending,backup)) goto done;
    }
    if (replace_file(temporary,target)) goto done;
#ifndef _WIN32
    /* The replacement is already committed. Match CFG save's best-effort directory sync. */
    int directory=open(parent,O_RDONLY);
    if (directory>=0) { if (fsync(directory)) perror("CFG directory sync");close(directory); }
#endif
    ret=0;
done:
    if (input) fclose(input);
    if (output) fclose(output);
    if (ret) remove(pending);
    return ret;
}

int config_file_copy_if_missing(const char *source, const char *target)
{
    if (!access(target, F_OK))
        return 0;
    if (errno != ENOENT)
        return -1;

    FILE *input = fopen(source, "rb");
    if (!input)
        return errno == ENOENT ? 0 : -1;

    char temporary[512];
    FILE *output = config_file_stage(target, temporary, sizeof(temporary));
    if (!output) {
        fclose(input);
        return -1;
    }

    int ret = copy_stream(input, output);
    if (fclose(input) != 0)
        ret = -1;
    if (!ret)
        ret = config_file_sync(output);
    if (fclose(output) != 0)
        ret = -1;
    if (!ret && !config_file_commit(temporary, target))
        return 1;
    remove(temporary);
    return -1;
}
