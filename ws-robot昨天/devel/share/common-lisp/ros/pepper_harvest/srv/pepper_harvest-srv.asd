
(cl:in-package :asdf)

(defsystem "pepper_harvest-srv"
  :depends-on (:roslisp-msg-protocol :roslisp-utils )
  :components ((:file "_package")
    (:file "TriggerCut" :depends-on ("_package_TriggerCut"))
    (:file "_package_TriggerCut" :depends-on ("_package"))
  ))