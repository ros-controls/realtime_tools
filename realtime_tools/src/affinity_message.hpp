// Copyright (c) 2026, ros-controls developers
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the PickNik Inc. nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef AFFINITY_MESSAGE_HPP_
#define AFFINITY_MESSAGE_HPP_

#include <cerrno>
#include <cstring>
#include <string>

namespace realtime_tools::detail
{
// pthread_setaffinity_np returns the error number directly.
static inline std::string affinity_message(int result)
{
  switch (result) {
    case 0:
      return "Thread affinity set successfully!";
    case EFAULT:
      return "Call of sched_setaffinity with invalid cpuset!";
    case EINVAL:
      return "Call of sched_setaffinity with an invalid cpu core!";
    case ESRCH:
      return "Call of sched_setaffinity with a thread id/process id that is invalid or not found!";
    case EPERM:
      return "Call of sched_setaffinity with insufficient privileges!";
    default:
      return "Unknown error code: " + std::string(std::strerror(result));
  }
}
}  // namespace realtime_tools::detail

#endif  // AFFINITY_MESSAGE_HPP_
