#pragma once

#include <pqxx/pqxx>
#include "fleet_database.pb.h"

namespace operator_commands {

namespace db = fms::database::v1;

// A missing row is returned as an empty reply. A duplicate never grants permission to send.
db::OperatorCommandReply execute(pqxx::work& tx, const db::OperatorCommandRequest& request);

} // namespace operator_commands
