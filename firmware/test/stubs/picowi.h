#pragma once
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#undef htons  /* the host C library defines these as macros */
#undef htonl
#undef ntohs
#undef ntohl
#include "picowi_defs.h"
#include "picowi_ioctl.h"
#include "picowi_ip.h"
#include "picowi_event.h"
int link_check( void );
