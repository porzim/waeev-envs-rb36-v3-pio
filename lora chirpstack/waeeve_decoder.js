
// Decode decodes an array of bytes into an object.
//  - fPort contains the LoRaWAN fPort number
//  - bytes is an array of bytes, e.g. [225, 230, 255, 0]
// The function must return an object, e.g. {"temperature": 22.5}
function bin2String(array) {
  return String.fromCharCode.apply(String, array);
}

function bin2HexStr(arr)
 
{
    var str = "";
    for(var i=0; i<arr.length; i++)
    {

       var tmp = arr[i].toString(16);
       if(tmp.length == 1)
       {
           tmp = "0" + tmp;
       }
       str += tmp;
    }
    return str;
}

function Decode(fPort, bytes) 
{
  	var myObj = {"DecodeDataString":"", "DecodeDataHex":""};
  	var tostring=bin2String(bytes);
  	//var test=JSON.parse(tostring);
  
    var test=tostring.split(",");
    var data={};
    if(parseInt(test[6])==0)
    {
      data.bosch_BME_iaq=parseFloat(test[0]);
      data.MQ135=parseFloat(test[1]);
      data.PIR=parseFloat(test[2]);
      data.acc=parseFloat(test[3]);
      data.sound=parseFloat(test[4]);
      data.bosch_BME_Temprature=parseFloat(test[5]);
     

      return data;
    }
  else if(parseInt(test[6])==1)
  {
      data.bosch_BME_Pressure=parseFloat(test[0]);
      data.bosch_BME_Humidity=parseFloat(test[1]);
      data.bosch_BME_Gas=parseFloat(test[2]);
      data.bosch_BME_iaqAccuracy=parseFloat(test[3]);
      data.bosch_BME_co2Equivalent=parseFloat(test[4]);
      data.bosch_BME_breathVocEquivalent=parseFloat(test[5]);
    
      return data
  }
  else if(parseInt(test[6])==2)
  {
      data.bosch_BME_WQI=parseFloat(test[0]);
      data.light=parseFloat(test[1]);
      data.pm1=parseInt(test[2]);
      data.pm25=parseInt(test[3]);
      data.pm10=parseInt(test[4]);
      data.ion_pos_avg=parseFloat(test[5]);
      data.ion_neg_avg=parseFloat(test[7]);
    
      return data
  }
   
    //myObj.DecodeDataString = tostring;
    //return myObj;

}
