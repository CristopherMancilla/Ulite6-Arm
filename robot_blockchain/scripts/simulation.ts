import fs from "fs";
import { network } from "hardhat";

async function main() {

    console.log("======================================");
    console.log("     SIMULACIÓN ECONÓMICA DEL ROBOT");
    console.log("======================================");


    // ============================================================
    // CONEXIÓN CON LA RED
    // ============================================================

    const { ethers } = await network.connect();

    // ==========================================
    // CARGAR DIRECCIONES DE LOS CONTRATOS
    // ==========================================

    const deployments = JSON.parse(
        fs.readFileSync("deployments.json", "utf8")
    );

    const tokenAddress =
        deployments.robotToken;

    const financeAddress =
        deployments.robotFinance;

    const nftAddress =
        deployments.robotNFT;

    console.log("\nCONTRATOS CARGADOS");

    console.log(
        "RobotToken   :",
        tokenAddress
    );

    console.log(
        "RobotFinance :",
        financeAddress
    );

    console.log(
        "RobotNFT     :",
        nftAddress
    );

    // ============================================================
    // OBTENER CUENTAS
    // ============================================================

    const [
        robotWallet,
        cliente,
        proveedor
    ] = await ethers.getSigners();


    console.log("\nCUENTAS");
    console.log("--------------------------------------");

    console.log(
        "Robot     :",
        robotWallet.address
    );

    console.log(
        "Cliente   :",
        cliente.address
    );

    console.log(
        "Proveedor :",
        proveedor.address
    );


    // ============================================================
    // CONECTAR CON ROBOT TOKEN
    // ============================================================

    const robotToken =
        await ethers.getContractAt(
            "RobotToken",
            tokenAddress
        );


    // ============================================================
    // CONECTAR CON ROBOT FINANCE
    // ============================================================

    const robotFinance =
        await ethers.getContractAt(
            "RobotFinance",
            financeAddress
        );

    // ============================================================
    // CONECTAR CON ROBOT NFT
    // ============================================================

    const robotNFT =
        await ethers.getContractAt(
            "RobotNFT",
            nftAddress
        );

    // ============================================================
    // SALDOS INICIALES
    // ============================================================

    console.log("\nSALDOS INICIALES");
    console.log("--------------------------------------");


    const saldoRobotInicial =
        await robotToken.balanceOf(
            robotWallet.address
        );


    const saldoClienteInicial =
        await robotToken.balanceOf(
            cliente.address
        );


    const saldoProveedorInicial =
        await robotToken.balanceOf(
            proveedor.address
        );


    console.log(
        "Robot:",
        ethers.formatEther(
            saldoRobotInicial
        ),
        "RBT"
    );


    console.log(
        "Cliente:",
        ethers.formatEther(
            saldoClienteInicial
        ),
        "RBT"
    );


    console.log(
        "Proveedor:",
        ethers.formatEther(
            saldoProveedorInicial
        ),
        "RBT"
    );


    // ============================================================
    // TRANSFERIR RBT AL CLIENTE
    // ============================================================

    console.log("\nTRANSFERENCIA AL CLIENTE");
    console.log("--------------------------------------");


    const cantidadCliente =
        ethers.parseEther("1000");


    const transferencia =
        await robotToken.transfer(
            cliente.address,
            cantidadCliente
        );


    await transferencia.wait();


    console.log(
        "Cliente recibió:",
        ethers.formatEther(
            cantidadCliente
        ),
        "RBT"
    );


    // ============================================================
    // COMPROBAR SALDO DEL CLIENTE
    // ============================================================

    const saldoCliente =
        await robotToken.balanceOf(
            cliente.address
        );


    console.log(
        "Saldo actual del cliente:",
        ethers.formatEther(
            saldoCliente
        ),
        "RBT"
    );


    // ============================================================
    // CLIENTE PAGA AL ROBOT
    // ============================================================

    console.log("\nPAGO DEL CLIENTE");
    console.log("--------------------------------------");


    const precioServicio =
        ethers.parseEther("500");


    const pago =
        await (robotToken
            .connect(cliente) as any)
            .transfer(
                robotWallet.address,
                precioServicio
            );


    await pago.wait();


    console.log(
        "Cliente pagó:",
        ethers.formatEther(
            precioServicio
        ),
        "RBT"
    );


    // ============================================================
    // COMPROBAR SALDOS DESPUÉS DEL PAGO
    // ============================================================

    const saldoRobotDespuesPago =
        await robotToken.balanceOf(
            robotWallet.address
        );


    const saldoClienteDespuesPago =
        await robotToken.balanceOf(
            cliente.address
        );


    console.log(
        "Saldo del robot:",
        ethers.formatEther(
            saldoRobotDespuesPago
        ),
        "RBT"
    );


    console.log(
        "Saldo del cliente:",
        ethers.formatEther(
            saldoClienteDespuesPago
        ),
        "RBT"
    );


    // ============================================================
    // CREAR SERVICIO
    // ============================================================

    console.log("\nCREANDO SERVICIO");
    console.log("--------------------------------------");


    const crearServicioTx =
        await robotFinance.crearServicio(
            cliente.address,
            "Retrato Artístico",
            "Retrato generado por el brazo robótico."
        );


    const receipt =
        await crearServicioTx.wait();


    console.log(
        "Transacción del servicio:",
        receipt.hash
    );


    // ============================================================
    // OBTENER ID DEL SERVICIO DESDE EL EVENTO
    // ============================================================

    const evento =
        receipt.logs.find(
            (log: any) => {

                try {

                    const parsed =
                        robotFinance.interface.parseLog({
                            topics: log.topics,
                            data: log.data
                        });


                    return (
                        parsed?.name ===
                        "EstadoServicioActualizado"
                    );

                } catch {

                    return false;

                }
            }
        );


    if (!evento) {

        throw new Error(
            "No se encontró el evento EstadoServicioActualizado."
        );
    }


    const parsedEvento =
        robotFinance.interface.parseLog({
            topics: evento.topics,
            data: evento.data
        });


    const idServicio =
        parsedEvento!.args[0];


    console.log(
        "Servicio creado correctamente."
    );


    console.log(
        "ID del servicio:",
        idServicio.toString()
    );


    // ============================================================
    // CONSULTAR SERVICIO
    // ============================================================

    const servicio =
        await robotFinance.obtenerServicio(
            idServicio
        );


    console.log(
        "Cliente del servicio:",
        servicio.cliente
    );


    console.log(
        "Nombre:",
        servicio.nombreServicio
    );


    console.log(
        "Descripción:",
        servicio.descripcion
    );


    console.log(
        "Estado inicial:",
        servicio.estado.toString()
    );


    // ============================================================
    // REGISTRAR INGRESO
    // ============================================================

    console.log("\nREGISTRANDO INGRESO");
    console.log("--------------------------------------");


    const ingreso =
        await robotFinance.registrarIngresoServicio(
            idServicio,
            precioServicio,
            "Pago por retrato artístico"
        );


    await ingreso.wait();


    console.log(
        "Ingreso registrado:",
        ethers.formatEther(
            precioServicio
        ),
        "RBT"
    );


    // ============================================================
    // CONSULTAR PATRIMONIO
    // ============================================================

    let patrimonio =
        await robotFinance.obtenerPatrimonio();


    console.log(
        "Patrimonio del robot:",
        ethers.formatEther(
            patrimonio
        ),
        "RBT"
    );


    // ============================================================
    // CONSULTAR BALANCE
    // ============================================================

    let balance =
        await robotFinance.obtenerBalance();


    console.log(
        "Ingresos:",
        ethers.formatEther(
            balance[0]
        ),
        "RBT"
    );


    console.log(
        "Gastos:",
        ethers.formatEther(
            balance[1]
        ),
        "RBT"
    );


    console.log(
        "Patrimonio:",
        ethers.formatEther(
            balance[2]
        ),
        "RBT"
    );

    // ============================================================
    // EVALUAR COMPRA AUTONOMA
    // ============================================================

    console.log("\n## EVALUACION DE INVENTARIO");
    console.log("--------------------------------------");

    const material =
        "Papel A4";

    const stockInicial = 1;
    const stockMinimo = 3;
    const costoUnitario = ethers.parseEther("20");


    const compraPlanificada =
        await robotFinance.agregarMaterial(
            material,
            stockInicial,
            stockMinimo,
            costoUnitario,
            1,
            proveedor.address
        );


    const compraReceipt =
        await compraPlanificada.wait();


    console.log(
        "Material registrado para la evaluacion."
    );

    console.log(
        "Material:",
        material
    );

    console.log(
        "Stock actual:",
        stockInicial
    );

    console.log(
        "Transacción:",
        compraReceipt.hash
    );
    
    const [necesitaCompra, cantidadComprar, costoTotal] =
        await robotFinance.evaluarCompraMaterial(material);

    console.log("Stock minimo:", stockMinimo);
    console.log("Necesita compra:", necesitaCompra ? "SI" : "NO");
    console.log("Cantidad calculada:", cantidadComprar.toString());
    console.log("Costo total:", ethers.formatEther(costoTotal), "RBT");

    await (
        await robotFinance.planificarCompra(
            idServicio,
            material,
            cantidadComprar
        )
    ).wait();
    console.log("Compra planificada para el servicio.");

    // ============================================================
    // DECIDIR Y EJECUTAR COMPRA AUTONOMA
    // ============================================================

    console.log("\n## DECISION Y COMPRA AUTONOMA");
    console.log("--------------------------------------");


    console.log("Patrimonio disponible:", ethers.formatEther(patrimonio), "RBT");
    console.log("Costo de compra:", ethers.formatEther(costoTotal), "RBT");

    if (!necesitaCompra || patrimonio < costoTotal) {
        throw new Error("La compra autonoma no puede ser autorizada.");
    }

    await (
        await robotFinance.autorizarCompraMaterial(idServicio, material)
    ).wait();
    console.log("Compra autorizada.");

    await (
        await robotToken.approve(financeAddress, costoTotal)
    ).wait();
    console.log("Fondos RBT autorizados para el proveedor.");

    const gasto = await robotFinance.comprarMaterial(material);
    await gasto.wait();


    console.log(
        "Gasto registrado:",
        ethers.formatEther(
            costoTotal
        ),
        "RBT"
    );


    // ============================================================
    // BALANCE DESPUÉS DEL GASTO
    // ============================================================

    balance =
        await robotFinance.obtenerBalance();


    console.log(
        "\nBALANCE DESPUÉS DEL GASTO"
    );

    console.log("--------------------------------------");


    console.log(
        "Ingresos:",
        ethers.formatEther(
            balance[0]
        ),
        "RBT"
    );


    console.log(
        "Gastos:",
        ethers.formatEther(
            balance[1]
        ),
        "RBT"
    );


    console.log(
        "Patrimonio:",
        ethers.formatEther(
            balance[2]
        ),
        "RBT"
    );

    const materialFinal = await robotFinance.obtenerMaterial(material);
    console.log("Stock final:", materialFinal.cantidad.toString());

    const movimientoCompra = await robotFinance.obtenerUltimoMovimiento();
    console.log("Movimiento de compra:", movimientoCompra.idMovimiento.toString());
    console.log("Servicio asociado:", movimientoCompra.idServicio.toString());
    console.log("Categoria:", movimientoCompra.categoria.toString());
    console.log("Proveedor:", movimientoCompra.contraparte);


    // ============================================================
    // FINALIZAR SERVICIO
    // ============================================================

    console.log("\nFINALIZANDO SERVICIO");
    console.log("--------------------------------------");


    const finalizar =
        await robotFinance.actualizarEstadoServicio(
            idServicio,
            2 // EstadoServicio.Finalizado
        );


    await finalizar.wait();

    // ============================================================
    // EMITIR NFT DEL PRODUCTO FINAL
    // ============================================================

    console.log("\nCERTIFICANDO PRODUCTO FINAL");
    console.log("--------------------------------------");


    const metadataURI =
        "ipfs://metadata-retrato-1";


    const descripcionNFT =
        "Certificado digital de un retrato artístico generado por el sistema robótico.";


    const emitirNFT =
        await robotNFT.emitirCertificado(
            cliente.address,
            idServicio,
            descripcionNFT,
            metadataURI
        );


    const nftReceipt =
        await emitirNFT.wait();

    const eventoNFT =
        nftReceipt.logs.find(
            (log: any) => {

                try {

                    const parsed =
                        robotNFT.interface.parseLog({
                            topics: log.topics,
                            data: log.data
                        });

                    return (
                        parsed?.name ===
                        "NFTEmitido"
                    );

                } catch {

                    return false;

                }
            }
        );


    if (!eventoNFT) {

        throw new Error(
            "No se encontró el evento NFTEmitido."
        );
    }


    const parsedNFT =
        robotNFT.interface.parseLog({
            topics: eventoNFT.topics,
            data: eventoNFT.data
        });


    const nftId =
        parsedNFT!.args[0];

    // ============================================================
    // ASOCIAR NFT AL SERVICIO
    // ============================================================

    console.log("\nASOCIANDO NFT AL SERVICIO");
    console.log("--------------------------------------");


    const asociarNFT =
        await robotFinance.asociarNFTServicio(
            idServicio,
            nftId
        );


    const asociarReceipt =
        await asociarNFT.wait();


    console.log(
        "NFT asociado correctamente."
    );

    console.log(
        "Servicio:",
        idServicio.toString()
    );

    console.log(
        "NFT:",
        nftId.toString()
    );

    console.log(
        "Transacción:",
        asociarReceipt.hash
    );        

    console.log(
        "NFT emitido:",
        nftId.toString()
    );

    console.log(
        "Producto certificado correctamente."
    );

    console.log(
        "Cliente:",
        cliente.address
    );

    console.log(
        "Servicio:",
        idServicio.toString()
    );

    console.log(
        "Metadata:",
        metadataURI
    );

    console.log(
        "Transacción NFT:",
        nftReceipt.hash
    );

    const propietarioNFT =
        await robotNFT.ownerOf(nftId);


    console.log(
        "Propietario del NFT:",
        propietarioNFT
    );

    const certificado =
        await robotNFT.certificados(nftId);


    console.log(
        "ID del servicio asociado:",
        certificado.idServicio.toString()
    );

    console.log(
        "Descripción:",
        certificado.descripcion
    );

    console.log(
        "Servicio finalizado correctamente."
    );

    // ============================================================
    // VERIFICAR SERVICIO Y NFT
    // ============================================================

    console.log("\nVERIFICANDO SERVICIO");
    console.log("--------------------------------------");


    const servicioActualizado =
        await robotFinance.obtenerServicio(
            idServicio
        );


    console.log(
        "Servicio:",
        servicioActualizado.idServicio.toString()
    );

    console.log(
        "Cliente:",
        servicioActualizado.cliente
    );

    console.log(
        "Estado:",
        servicioActualizado.estado.toString()
    );

    console.log(
        "NFT asociado:",
        servicioActualizado.nftId.toString()
    );

    // ============================================================
    // CONSULTAR ESTADO FINAL
    // ============================================================

    const servicioFinal =
        await robotFinance.obtenerServicio(
            idServicio
        );


    console.log(
        "Estado final:",
        servicioFinal.estado.toString()
    );


    // ============================================================
    // SALDOS FINALES DE RBT
    // ============================================================

    const saldoRobotFinal =
        await robotToken.balanceOf(
            robotWallet.address
        );


    const saldoClienteFinal =
        await robotToken.balanceOf(
            cliente.address
        );


    const saldoProveedorFinal =
        await robotToken.balanceOf(
            proveedor.address
        );


    console.log("\nSALDOS FINALES DE RBT");
    console.log("--------------------------------------");


    console.log(
        "Robot:",
        ethers.formatEther(
            saldoRobotFinal
        ),
        "RBT"
    );


    console.log(
        "Cliente:",
        ethers.formatEther(
            saldoClienteFinal
        ),
        "RBT"
    );


    console.log(
        "Proveedor:",
        ethers.formatEther(
            saldoProveedorFinal
        ),
        "RBT"
    );


    // ============================================================
    // RESUMEN
    // ============================================================

    console.log("\n======================================");
    console.log("       SIMULACIÓN COMPLETADA");
    console.log("======================================");

    console.log(
        "Servicio:",
        idServicio.toString()
    );

    console.log(
        "Ingresos:",
        ethers.formatEther(
            balance[0]
        ),
        "RBT"
    );

    console.log(
        "Gastos:",
        ethers.formatEther(
            balance[1]
        ),
        "RBT"
    );

    console.log(
        "Patrimonio:",
        ethers.formatEther(
            balance[2]
        ),
        "RBT"
    );

    console.log("======================================");
}


// ================================================================
// EJECUTAR
// ================================================================

main().catch((error) => {

    console.error(error);

    process.exitCode = 1;

});
