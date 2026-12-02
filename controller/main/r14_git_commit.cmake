# Writes OUT: #define R14_GIT_COMMIT "<short hash>" of the checkout SRC is in, with "-dirty"
# when a tracked file differs from that commit. The lock files the component manager
# rewrites at every build are not sources and do not count. The file is written only when
# its text changes, so nothing is compiled again for the same commit.
execute_process(COMMAND git -C "${SRC}" rev-parse --short=7 HEAD OUTPUT_VARIABLE hash OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE failed)
if(failed OR hash STREQUAL "")
    set(hash "unknown")
else()
    execute_process(COMMAND git -C "${SRC}" status --porcelain --untracked-files=no -- :/ ":(top,exclude,glob)**/dependencies*.lock" ":(top,exclude,glob)**/dependencies.lock"
        OUTPUT_VARIABLE changed OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE failed)
    if(failed OR NOT changed STREQUAL "")
        string(APPEND hash "-dirty")
    endif()
endif()
set(text "#define R14_GIT_COMMIT \"${hash}\"\n")
set(old "")
if(EXISTS "${OUT}")
    file(READ "${OUT}" old)
endif()
if(NOT old STREQUAL text)
    file(WRITE "${OUT}" "${text}")
endif()
