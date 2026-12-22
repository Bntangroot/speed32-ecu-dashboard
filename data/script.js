async function updateDashboard() {

    try {

        const response = await fetch("/api");

        const data = await response.json();

        document.getElementById("rpm").innerHTML =
            data.rpm;

        document.getElementById("speed").innerHTML =
            data.speed + " km/h";

        document.getElementById("battery").innerHTML =
            Number(data.battery).toFixed(2) + " V";

        document.getElementById("tps").innerHTML =
            data.tps + " %";

        document.getElementById("ect").innerHTML =
            Number(data.ect).toFixed(1) + " °C";

        document.getElementById("iat").innerHTML =
            Number(data.iat).toFixed(1) + " °C";

        document.getElementById("map").innerHTML =
            Number(data.map).toFixed(1) + " kPa";

        document.getElementById("ambient").innerHTML =
            Number(data.ambient).toFixed(1) + " °C";

        document.getElementById("gps").innerHTML =
            Number(data.gps).toFixed(1) + " km/h";

        document.getElementById("engine").innerHTML =
            data.engine;

        document.getElementById("sidestand").innerHTML =
            data.sidestand;

        let status = document.getElementById("status");

        if(data.connected){

            status.className = "status online";

            status.innerHTML = "🟢 ECU CONNECTED";

        }else{

            status.className = "status offline";

            status.innerHTML = "🔴 ECU DISCONNECTED";

        }

    }
    catch(err){

        console.log(err);

    }

}

setInterval(updateDashboard,100);

updateDashboard();
