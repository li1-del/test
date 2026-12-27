; Auto-generated. Do not edit!


(cl:in-package pepper_harvest-srv)


;//! \htmlinclude TriggerCut-request.msg.html

(cl:defclass <TriggerCut-request> (roslisp-msg-protocol:ros-message)
  ((command
    :reader command
    :initarg :command
    :type cl:string
    :initform ""))
)

(cl:defclass TriggerCut-request (<TriggerCut-request>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <TriggerCut-request>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'TriggerCut-request)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name pepper_harvest-srv:<TriggerCut-request> is deprecated: use pepper_harvest-srv:TriggerCut-request instead.")))

(cl:ensure-generic-function 'command-val :lambda-list '(m))
(cl:defmethod command-val ((m <TriggerCut-request>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader pepper_harvest-srv:command-val is deprecated.  Use pepper_harvest-srv:command instead.")
  (command m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <TriggerCut-request>) ostream)
  "Serializes a message object of type '<TriggerCut-request>"
  (cl:let ((__ros_str_len (cl:length (cl:slot-value msg 'command))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_str_len) ostream))
  (cl:map cl:nil #'(cl:lambda (c) (cl:write-byte (cl:char-code c) ostream)) (cl:slot-value msg 'command))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <TriggerCut-request>) istream)
  "Deserializes a message object of type '<TriggerCut-request>"
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'command) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:slot-value msg 'command) __ros_str_idx) (cl:code-char (cl:read-byte istream)))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<TriggerCut-request>)))
  "Returns string type for a service object of type '<TriggerCut-request>"
  "pepper_harvest/TriggerCutRequest")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'TriggerCut-request)))
  "Returns string type for a service object of type 'TriggerCut-request"
  "pepper_harvest/TriggerCutRequest")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<TriggerCut-request>)))
  "Returns md5sum for a message object of type '<TriggerCut-request>"
  "c348f8d8cd3a80f54328aa4159009109")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'TriggerCut-request)))
  "Returns md5sum for a message object of type 'TriggerCut-request"
  "c348f8d8cd3a80f54328aa4159009109")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<TriggerCut-request>)))
  "Returns full string definition for message of type '<TriggerCut-request>"
  (cl:format cl:nil "# 剪刀动作指令: \"open\" | \"cut\" | \"close\"~%string command~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'TriggerCut-request)))
  "Returns full string definition for message of type 'TriggerCut-request"
  (cl:format cl:nil "# 剪刀动作指令: \"open\" | \"cut\" | \"close\"~%string command~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <TriggerCut-request>))
  (cl:+ 0
     4 (cl:length (cl:slot-value msg 'command))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <TriggerCut-request>))
  "Converts a ROS message object to a list"
  (cl:list 'TriggerCut-request
    (cl:cons ':command (command msg))
))
;//! \htmlinclude TriggerCut-response.msg.html

(cl:defclass <TriggerCut-response> (roslisp-msg-protocol:ros-message)
  ((success
    :reader success
    :initarg :success
    :type cl:boolean
    :initform cl:nil)
   (message
    :reader message
    :initarg :message
    :type cl:string
    :initform ""))
)

(cl:defclass TriggerCut-response (<TriggerCut-response>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <TriggerCut-response>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'TriggerCut-response)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name pepper_harvest-srv:<TriggerCut-response> is deprecated: use pepper_harvest-srv:TriggerCut-response instead.")))

(cl:ensure-generic-function 'success-val :lambda-list '(m))
(cl:defmethod success-val ((m <TriggerCut-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader pepper_harvest-srv:success-val is deprecated.  Use pepper_harvest-srv:success instead.")
  (success m))

(cl:ensure-generic-function 'message-val :lambda-list '(m))
(cl:defmethod message-val ((m <TriggerCut-response>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader pepper_harvest-srv:message-val is deprecated.  Use pepper_harvest-srv:message instead.")
  (message m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <TriggerCut-response>) ostream)
  "Serializes a message object of type '<TriggerCut-response>"
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if (cl:slot-value msg 'success) 1 0)) ostream)
  (cl:let ((__ros_str_len (cl:length (cl:slot-value msg 'message))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_str_len) ostream))
  (cl:map cl:nil #'(cl:lambda (c) (cl:write-byte (cl:char-code c) ostream)) (cl:slot-value msg 'message))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <TriggerCut-response>) istream)
  "Deserializes a message object of type '<TriggerCut-response>"
    (cl:setf (cl:slot-value msg 'success) (cl:not (cl:zerop (cl:read-byte istream))))
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'message) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:slot-value msg 'message) __ros_str_idx) (cl:code-char (cl:read-byte istream)))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<TriggerCut-response>)))
  "Returns string type for a service object of type '<TriggerCut-response>"
  "pepper_harvest/TriggerCutResponse")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'TriggerCut-response)))
  "Returns string type for a service object of type 'TriggerCut-response"
  "pepper_harvest/TriggerCutResponse")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<TriggerCut-response>)))
  "Returns md5sum for a message object of type '<TriggerCut-response>"
  "c348f8d8cd3a80f54328aa4159009109")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'TriggerCut-response)))
  "Returns md5sum for a message object of type 'TriggerCut-response"
  "c348f8d8cd3a80f54328aa4159009109")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<TriggerCut-response>)))
  "Returns full string definition for message of type '<TriggerCut-response>"
  (cl:format cl:nil "bool success~%string message~%~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'TriggerCut-response)))
  "Returns full string definition for message of type 'TriggerCut-response"
  (cl:format cl:nil "bool success~%string message~%~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <TriggerCut-response>))
  (cl:+ 0
     1
     4 (cl:length (cl:slot-value msg 'message))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <TriggerCut-response>))
  "Converts a ROS message object to a list"
  (cl:list 'TriggerCut-response
    (cl:cons ':success (success msg))
    (cl:cons ':message (message msg))
))
(cl:defmethod roslisp-msg-protocol:service-request-type ((msg (cl:eql 'TriggerCut)))
  'TriggerCut-request)
(cl:defmethod roslisp-msg-protocol:service-response-type ((msg (cl:eql 'TriggerCut)))
  'TriggerCut-response)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'TriggerCut)))
  "Returns string type for a service object of type '<TriggerCut>"
  "pepper_harvest/TriggerCut")