# A2A görev yaşam döngüsü: submitted -> working -> completed (veya failed/canceled).
# Topic: /fleet/task_status

uint8 SUBMITTED = 0
uint8 WORKING = 1
uint8 COMPLETED = 2
uint8 FAILED = 3
uint8 CANCELED = 4

std_msgs/Header header
string task_id
string agent_id                 # SUBMITTED durumunda boş olabilir
uint8 status                    # yukarıdaki sabitlerden biri
string message
