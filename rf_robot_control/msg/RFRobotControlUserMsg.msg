
# RFRobotControlUserMsg

# Type => Importance of the message
uint8 type

# Expected message types constants.
# These constants have to match #DHStatusMessageType
uint8 TYPE_Debug=0
uint8 TYPE_Info=1
uint8 TYPE_Warning=2
uint8 TYPE_Error=3
uint8 TYPE_Fatal=4

# The message to print to the User
string message
