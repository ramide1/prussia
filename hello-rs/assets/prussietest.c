/* Minimal IOP test module: RPC server + client to an EE-hosted server.
 * Source kept in hello-rs/assets/prussietest.c in the Prussia repo.
 *
 * sceSifInitRpc is called once from _start: its two system-flag waits
 * (0x100 in sceSifInitCmd, 0x800 at the end of sceSifInitRpc) consume
 * the bits on PCSX2, so calling it from both threads would leave the
 * second thread blocked forever. */
#include "irx_imports.h"

#include <loadcore.h>
#include <sifcmd.h>
#include <sifrpc.h>
#include <string.h>
#include <thbase.h>

IRX_ID("PrussiaTest", 1, 1);

#define PRUSSIA_SID 0x50535554
#define EE_SID      0x50535256

static SifRpcDataQueue_t rpc_queue __attribute__((aligned(16)));
static SifRpcServerData_t rpc_server __attribute__((aligned(16)));
static u8 rpc_buffer[512] __attribute__((aligned(16)));
static char response[512];
static char client_status[256];
static SifRpcClientData_t ee_cd;
static char ee_recv[64];

static void *rpc_handler(int command, void *buffer, int size)
{
    (void)buffer;
    (void)size;
    memset(response, 0, sizeof(response));
    if (command == 1) {
        memcpy(response, "client-result:", 14);
        strncat(response, client_status, sizeof(response) - 15);
        return response;
    }
    return response;
}

static void rpc_thread(void *param)
{
    (void)param;
    sceSifSetRpcQueue(&rpc_queue, GetThreadId());
    sceSifRegisterRpc(&rpc_server, PRUSSIA_SID, rpc_handler, rpc_buffer, 0, 0, &rpc_queue);
    sceSifRpcLoop(&rpc_queue);
}

static void client_thread(void *param)
{
    int i;
    int res;
    (void)param;
    memset(&ee_cd, 0, sizeof(ee_cd));
    for (i = 0; i < 200; i++) {
        if (sceSifBindRpc(&ee_cd, EE_SID, 0) >= 0 && ee_cd.server != NULL)
            break;
    }
    if (ee_cd.server == NULL) {
        strcpy(client_status, "bind-failed");
        return;
    }
    memset(ee_recv, 0, sizeof(ee_recv));
    res = sceSifCallRpc(&ee_cd, 1, 0, "ping from iop", 13, ee_recv, sizeof(ee_recv), NULL, NULL);
    if (res < 0) {
        strcpy(client_status, "call-failed");
        return;
    }
    strcpy(client_status, "bind-ok call-ok resp=");
    strncat(client_status, ee_recv, sizeof(client_status) - 24);
}

int _start(int argc, char *argv[])
{
    iop_thread_t param;
    int th;

    (void)argc;
    (void)argv;

    strcpy(client_status, "not-run");
    sceSifInitRpc(0);

    param.attr = TH_C;
    param.thread = rpc_thread;
    param.priority = 40;
    param.stacksize = 0x2000;
    param.option = 0;
    th = CreateThread(&param);
    if (th > 0) {
        StartThread(th, NULL);
    } else {
        return MODULE_NO_RESIDENT_END;
    }

    param.thread = client_thread;
    param.stacksize = 0x2000;
    th = CreateThread(&param);
    if (th > 0) {
        StartThread(th, NULL);
        return MODULE_RESIDENT_END;
    }
    return MODULE_NO_RESIDENT_END;
}
