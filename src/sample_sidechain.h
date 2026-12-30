// SPDX-License-Identifier: MIT
// A plug-in effect picks what keys it: the host extension "sample.sidechain-host/1".
//
// An effect that has a sidechain input (a second input audio port, not the main one) is played what its KEY says: Off,
// a track or a bus, picked on the effect's SIDECHAIN page. A plug-in that draws its own screen may let its user pick
// the KEY there, and tell the host with set_key(): Melodee sets the KEY of the plug-in's effect slot as its page
// would, so the SIDECHAIN page, the project and the engine all show and keep the one choice. Asked from the host's
// extension list:
//
//     auto* sc = (const sample_sidechain_host*) host->get_extension (host, SAMPLE_SIDECHAIN_CLAP_HOST);
//     if (sc) sc->set_key (host, key);
#pragma once
#include <stdint.h>

#define SAMPLE_SIDECHAIN_CLAP_HOST "sample.sidechain-host/1"

// The keys an effect's SIDECHAIN page offers, in the order of its KEY knob.
#define SAMPLE_SIDECHAIN_OFF 0
#define SAMPLE_SIDECHAIN_TRACK(n) (n)        // track n, 1 to 16
#define SAMPLE_SIDECHAIN_BUS(n) (17 + (n))   // bus n, 0 to 3 (A to D)
#define SAMPLE_SIDECHAIN_KEYS 21             // the number of them

typedef struct sample_sidechain_host
{
    // Any thread. `key`: one of the above; any other is ignored. Taken by the shell a few times a second.
    void (*set_key) (const void* host, uint32_t key);
} sample_sidechain_host;
