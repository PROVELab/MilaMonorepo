#pragma once

#include "FusionBuffers.hpp"
#include "Sources.hpp"

// Output thread: hands every new result to the sink (Path Creation, logging) until stopped.
void runOutputThread(FusionBuffers& buffers, ResultSink& sink);
