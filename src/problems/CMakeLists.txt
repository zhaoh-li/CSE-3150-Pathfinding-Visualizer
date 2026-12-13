# Owner: B. Add each new .cpp to SOURCES in the week your TODO file schedules it,
# e.g. SOURCES Problem.cpp
# While SOURCES is empty, this folder builds as a header-only library.
pf_library(pf_problems
    SOURCES Problem.cpp Tour.cpp SpanningTree.cpp
    DEPS pf_core
)