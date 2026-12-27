;; Auto-generated. Do not edit!


(when (boundp 'pepper_harvest::TriggerCut)
  (if (not (find-package "PEPPER_HARVEST"))
    (make-package "PEPPER_HARVEST"))
  (shadow 'TriggerCut (find-package "PEPPER_HARVEST")))
(unless (find-package "PEPPER_HARVEST::TRIGGERCUT")
  (make-package "PEPPER_HARVEST::TRIGGERCUT"))
(unless (find-package "PEPPER_HARVEST::TRIGGERCUTREQUEST")
  (make-package "PEPPER_HARVEST::TRIGGERCUTREQUEST"))
(unless (find-package "PEPPER_HARVEST::TRIGGERCUTRESPONSE")
  (make-package "PEPPER_HARVEST::TRIGGERCUTRESPONSE"))

(in-package "ROS")





(defclass pepper_harvest::TriggerCutRequest
  :super ros::object
  :slots (_command ))

(defmethod pepper_harvest::TriggerCutRequest
  (:init
   (&key
    ((:command __command) "")
    )
   (send-super :init)
   (setq _command (string __command))
   self)
  (:command
   (&optional __command)
   (if __command (setq _command __command)) _command)
  (:serialization-length
   ()
   (+
    ;; string _command
    4 (length _command)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; string _command
       (write-long (length _command) s) (princ _command s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; string _command
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setq _command (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
   ;;
   self)
  )

(defclass pepper_harvest::TriggerCutResponse
  :super ros::object
  :slots (_success _message ))

(defmethod pepper_harvest::TriggerCutResponse
  (:init
   (&key
    ((:success __success) nil)
    ((:message __message) "")
    )
   (send-super :init)
   (setq _success __success)
   (setq _message (string __message))
   self)
  (:success
   (&optional (__success :null))
   (if (not (eq __success :null)) (setq _success __success)) _success)
  (:message
   (&optional __message)
   (if __message (setq _message __message)) _message)
  (:serialization-length
   ()
   (+
    ;; bool _success
    1
    ;; string _message
    4 (length _message)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; bool _success
       (if _success (write-byte -1 s) (write-byte 0 s))
     ;; string _message
       (write-long (length _message) s) (princ _message s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; bool _success
     (setq _success (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;; string _message
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setq _message (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
   ;;
   self)
  )

(defclass pepper_harvest::TriggerCut
  :super ros::object
  :slots ())

(setf (get pepper_harvest::TriggerCut :md5sum-) "c348f8d8cd3a80f54328aa4159009109")
(setf (get pepper_harvest::TriggerCut :datatype-) "pepper_harvest/TriggerCut")
(setf (get pepper_harvest::TriggerCut :request) pepper_harvest::TriggerCutRequest)
(setf (get pepper_harvest::TriggerCut :response) pepper_harvest::TriggerCutResponse)

(defmethod pepper_harvest::TriggerCutRequest
  (:response () (instance pepper_harvest::TriggerCutResponse :init)))

(setf (get pepper_harvest::TriggerCutRequest :md5sum-) "c348f8d8cd3a80f54328aa4159009109")
(setf (get pepper_harvest::TriggerCutRequest :datatype-) "pepper_harvest/TriggerCutRequest")
(setf (get pepper_harvest::TriggerCutRequest :definition-)
      "# 剪刀动作指令: \"open\" | \"cut\" | \"close\"
string command
---
bool success
string message

")

(setf (get pepper_harvest::TriggerCutResponse :md5sum-) "c348f8d8cd3a80f54328aa4159009109")
(setf (get pepper_harvest::TriggerCutResponse :datatype-) "pepper_harvest/TriggerCutResponse")
(setf (get pepper_harvest::TriggerCutResponse :definition-)
      "# 剪刀动作指令: \"open\" | \"cut\" | \"close\"
string command
---
bool success
string message

")



(provide :pepper_harvest/TriggerCut "c348f8d8cd3a80f54328aa4159009109")


