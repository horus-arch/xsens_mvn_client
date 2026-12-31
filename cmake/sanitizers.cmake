# Usage: target_enable_sanitizer(<target>), with -DENABLE_SANITIZER=address or =thread

set(ENABLE_SANITIZER "" CACHE STRING "address (with undefined behaviour), thread, or empty")

function(target_enable_sanitizer target)
    if(NOT ENABLE_SANITIZER)
        return()
    endif()
    if(ENABLE_SANITIZER STREQUAL "address")
        set(flags -fsanitize=address,undefined -fno-sanitize-recover=all)
    elseif(ENABLE_SANITIZER STREQUAL "thread")
        set(flags -fsanitize=thread)
        # asio has a fence that this sanitizer does not know
        target_compile_options(${target} PRIVATE $<$<CXX_COMPILER_ID:GNU>:-Wno-tsan>)
    else()
        message(FATAL_ERROR "ENABLE_SANITIZER is '${ENABLE_SANITIZER}', not address or thread")
    endif()
    target_compile_options(${target} PRIVATE ${flags} -fno-omit-frame-pointer)
    target_link_options(${target} PUBLIC ${flags})
endfunction()
