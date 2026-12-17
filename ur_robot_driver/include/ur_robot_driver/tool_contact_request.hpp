// Copyright 2026 Universal Robots A/S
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
//    * Neither the name of the {copyright_holder} nor the names of its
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

#ifndef UR_ROBOT_DRIVER__TOOL_CONTACT_REQUEST_HPP_
#define UR_ROBOT_DRIVER__TOOL_CONTACT_REQUEST_HPP_

namespace ur_robot_driver
{
// Values of the tool contact command and state interfaces. They mirror the constants of the same
// names in ur_controllers::ToolContactController.
constexpr double TOOL_CONTACT_STANDBY = 1.0;
constexpr double TOOL_CONTACT_WAITING_BEGIN = 2.0;
constexpr double TOOL_CONTACT_EXECUTING = 3.0;
constexpr double TOOL_CONTACT_FAILURE_BEGIN = 4.0;
constexpr double TOOL_CONTACT_WAITING_END = 5.0;
constexpr double TOOL_CONTACT_SUCCESS_END = 6.0;
constexpr double TOOL_CONTACT_FAILURE_END = 7.0;
static constexpr double TOOL_CONTACT_ABORT = 8.0;

enum class ToolContactRequest
{
  NONE,
  START,
  END
};

/*!
 * \brief What the hardware interface has to send to the robot for the tool contact command it reads
 * in one write() cycle.
 *
 * The controller keeps its command at TOOL_CONTACT_WAITING_BEGIN for as long as tool contact is
 * executing, and at TOOL_CONTACT_WAITING_END after a detected contact until the next goal. The
 * command is read in every cycle, but each request must reach the robot only once:
 *
 *  - Starting again would also reset the result to "executing". A result that the robot reported
 *    between the controller's update() and the hardware interface's write() would be overwritten
 *    before the controller could read it, and the robot reports it only once.
 *  - The robot answers every end request it receives outside of a contact with a result of its own.
 *
 * \param commanded_state Value of the tool contact command interface
 * \param current_state Value of the tool contact state interface
 */
inline ToolContactRequest toolContactRequest(const double commanded_state, const double current_state)
{
  if (commanded_state == TOOL_CONTACT_WAITING_BEGIN && current_state != TOOL_CONTACT_EXECUTING) {
    return ToolContactRequest::START;
  }
  if (commanded_state == TOOL_CONTACT_WAITING_END && current_state != TOOL_CONTACT_SUCCESS_END) {
    return ToolContactRequest::END;
  }
  return ToolContactRequest::NONE;
}

/*!
 * \brief One write() cycle of the tool contact handshake: sends what toolContactRequest() asks for
 * and updates the state and result interfaces accordingly.
 *
 * The result is set to "executing" only together with a start request that was sent. In every other
 * cycle it is left alone, so that a result reported by the robot stays in place until the controller
 * has read it.
 *
 * \param commanded_state Value of the tool contact command interface
 * \param state Value of the tool contact state interface, updated
 * \param result Value of the tool contact result interface, updated
 * \param start_tool_contact Sends the start request to the robot, returns whether it was sent
 * \param end_tool_contact Sends the end request to the robot, returns whether it was sent
 */
template <typename StartToolContact, typename EndToolContact>
bool processToolContactCommand(const double commanded_state, double& state, double& result,
                               StartToolContact&& start_tool_contact, EndToolContact&& end_tool_contact)
{
  bool write_success = true;
  if (commanded_state == TOOL_CONTACT_ABORT) {
    return write_success;
  }
  switch (toolContactRequest(commanded_state, state)) {
    case ToolContactRequest::START:
      write_success = start_tool_contact();
      if (write_success) {
        state = TOOL_CONTACT_EXECUTING;
        result = TOOL_CONTACT_EXECUTING;
      } else {
        state = TOOL_CONTACT_FAILURE_BEGIN;
      }
      break;
    case ToolContactRequest::END:
      write_success = end_tool_contact();
      state = write_success ? TOOL_CONTACT_SUCCESS_END : TOOL_CONTACT_FAILURE_END;
      break;
    case ToolContactRequest::NONE:
      if (commanded_state != TOOL_CONTACT_WAITING_BEGIN && commanded_state != TOOL_CONTACT_WAITING_END) {
        state = commanded_state;
      }
      break;
  }
  return write_success;
}

/*!
 * \brief Resets the tool contact interfaces when the tool contact controller is stopped.
 *
 * The abort command stays in place until the controller acknowledges it with standby. This also
 * aborts the goal if another stop fails and the controller remains active. After a successful
 * deactivation, on_activate() clears the command instead. Resetting the state allows a subsequent
 * goal to send a new start request.
 *
 * \param commanded_state Value of the tool contact command interface, set to abort until acknowledged
 * \param state Value of the tool contact state interface, reset to standby
 * \param result Value of the tool contact result interface, reset to "executing" (no result)
 */
inline void resetToolContactOnStop(double& commanded_state, double& state, double& result)
{
  commanded_state = TOOL_CONTACT_ABORT;
  state = TOOL_CONTACT_STANDBY;
  result = TOOL_CONTACT_EXECUTING;
}

}  // namespace ur_robot_driver

#endif  // UR_ROBOT_DRIVER__TOOL_CONTACT_REQUEST_HPP_
