# Short-lived veto/permission for one held route transition. Never a motion command.
string hold_id
builtin_interfaces/Time stamp
# Equal to stamp for a veto. Earlier of input expiration and the lease deadline.
builtin_interfaces/Time valid_until
string reason
