/* Minimal IOP RPC test server for Prussia SIF testing (not part of the repo). */
#include "irx_imports.h"

#include <loadcore.h>
#include <sifcmd.h>
#include <sifrpc.h>
#include <stdio.h>
#include <string.h>
#include <thbase.h>

IRX_ID("PrussiaTest", 1, 1);

#define PRUSSIA_SID 0x50535554

static SifRpcDataQueue_t rpc_queue __attribute__((aligned(16)));
static SifRpcServerData_t rpc_server __attribute__((aligned(16)));
static u8 rpc_buffer[512] __attribute__((aligned(16)));
static char response[512];

static void *rpc_handler(int command, void *buffer, int size)
{
    (void)buffer;
    memset(response, 0, sizeof(response));
    if (command == 1) {
        memcpy(response, "pong:PRUSSIA", 12);
        return response;
    }
    return response;
}

static volatile unsigned int markers[4];

static void rpc_thread(void *param)
{
    (void)param;
    markers[1] = 0x50525553; /* loop thread entered */
    sceSifRpcLoop(&rpc_queue);
}

int _start(int argc, char *argv[])
{
    iop_thread_t param;
    int th;

    (void)argc;
    (void)argv;
    markers[0] = 0x50525554; /* _start entered */

    param.attr = TH_C;
    param.thread = rpc_thread;
    param.priority = 40;
    param.stacksize = 0x2000;
    param.option = 0;
    th = CreateThread(&param);
    if (th > 0) {
        /* Register synchronously in _start (runs in loader thread):
           no dependence on the new thread being scheduled promptly.
           NOTE: no sceSifInitRpc - IOP-side InitCmd wait never completes
           for late-loaded modules on PCSX2; BIOS already initialized RPC. */
        sceSifSetRpcQueue(&rpc_queue, th);
        markers[2] = 0x22222222; /* after SetRpcQueue */
        sceSifRegisterRpc(&rpc_server, PRUSSIA_SID, rpc_handler, rpc_buffer, 0, 0, &rpc_queue);
        markers[3] = 0x33333333; /* after RegisterRpc */
            StartThread(th, NULL);
        return MODULE_RESIDENT_END;
    }
    return MODULE_NO_RESIDENT_END;
}
