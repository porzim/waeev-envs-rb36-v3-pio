// Encode encodes the given object into an array of bytes.
//  - fPort contains the LoRaWAN fPort number
//  - obj is an object, e.g. {"temperature": 22.5}
// The function must return an array of bytes, e.g. [225, 230, 255, 0]
function Encode(fPort, obj) {
  var l= new Array(30);
  if(obj)
  {
    if(obj.hasOwnProperty('fan'))
	  {
        l[0]=1;
        l[1]=obj.fan;  	
  	  }
    else if(obj.hasOwnProperty('pm_run'))
      {
        l[0]=2;
        l[1]=obj.pm_run;
      }

    
    else if(obj.hasOwnProperty('mqtt_hostname'))
      {
        l[0]=3;

        for(var i = 0; i < obj.mqtt_hostname.length; i++) {
          		l[i+1]= obj.mqtt_hostname.charCodeAt(i);
  			  
            }
      }
    else if(obj.hasOwnProperty('mqtt_port'))
      {
        l[0]=4;

        for(var i = 0; i < obj.mqtt_port.length; i++) {
          		l[i+1]= obj.mqtt_port.charCodeAt(i);
  			  
            }
      }
    else if(obj.hasOwnProperty('mqtt_username'))
      {
        l[0]=5;

        for(var i = 0; i < obj.mqtt_username.length; i++) {
          		l[i+1]= obj.mqtt_username.charCodeAt(i);
  			  
            }
      }
    else if(obj.hasOwnProperty('mqtt_password'))
      {
        l[0]=6;

        for(var i = 0; i < obj.mqtt_password.length; i++) {
          		l[i+1]= obj.mqtt_password.charCodeAt(i);
  			  
            }
      }
    


    
    	
 
  }
  return l;
}
