// SPDX-License-Identifier: MIT
pragma solidity ^0.8.28;

import "@openzeppelin/contracts/token/ERC20/IERC20.sol";

contract RobotFinance {

    // ============================================================
    // CONFIGURACIÓN FINANCIERA
    // ============================================================

    address public robotWallet;
    IERC20 public robotToken;

    uint256 public patrimonioRobot;
    uint256 public ingresosTotales;
    uint256 public gastosTotales;


    // ============================================================
    // CONTADORES
    // ============================================================

    uint256 private siguienteMovimiento = 1;
    uint256 private siguienteServicio = 1;
    uint256 private siguienteNFT = 1;


    // ============================================================
    // ENUMS
    // ============================================================

    enum TipoMovimiento {
        Ingreso,
        Gasto
    }

    enum EstadoServicio {
        Pendiente,
        EnProceso,
        Finalizado,
        Cancelado
    }

    enum EstadoMovimiento {
        Pendiente,
        Confirmado,
        Cancelado
    }

    enum CategoriaMovimiento {
        Servicio,
        Retrato,
        Materiales,
        Mantenimiento,
        NFT,
        Donacion,
        Otro
    }


    // ============================================================
    // STRUCTS
    // ============================================================

    struct Movimiento {

        uint256 idMovimiento;
        uint256 idServicio;
        TipoMovimiento tipo;
        EstadoMovimiento estado;
        uint256 monto;
        CategoriaMovimiento categoria;
        string descripcion;
        address contraparte;
        uint256 timestamp;
        uint256 nftId;
    }


    struct Servicio {
        uint256 idServicio;
        EstadoServicio estado;
        bool pagado;
        address cliente;
        string nombreServicio;
        string descripcion;
        uint256 fechaCreacion;
        uint256 nftId;
    }


    struct Material {
        string nombre;
        uint256 cantidad;
        uint256 stockMinimo;
        uint256 costoUnitario;
        // Cantidad de unidades utilizadas
        // por cada servicio.
        uint256 consumoPorServicio;
        address proveedor;
    }


    // ============================================================
    // MAPPINGS
    // ============================================================

    mapping(uint256 => Movimiento) public movimientos;

    mapping(uint256 => uint256[])
        public movimientosPorServicio;

    mapping(uint256 => Servicio)
        public servicios;

    mapping(address => uint256[])
        public serviciosPorCliente;

    mapping(bytes32 => Material)
        public inventario;


    // Lista de materiales.
    // Solidity no permite recorrer directamente un mapping,
    // por eso mantenemos sus claves.
    bytes32[] private clavesMateriales;


    // ============================================================
    // EVENTS
    // ============================================================

    event IngresoRegistrado(
        uint256 indexed idMovimiento,
        uint256 indexed idServicio,
        uint256 monto,
        address cliente
    );


    event GastoRegistrado(
        uint256 indexed idMovimiento,
        uint256 indexed idServicio,
        uint256 monto,
        address proveedor
    );


    event EstadoServicioActualizado(
        uint256 indexed idServicio,
        address cliente,
        EstadoServicio nuevoEstado
    );


    event NFTEmitido(
        uint256 indexed idServicio,
        uint256 nftId,
        address propietario
    );


    event CompraAutorizada(
        uint256 indexed idServicio,
        string material,
        uint256 cantidad
    );


    event PatrimonioActualizado(
        uint256 nuevoPatrimonio
    );


    event MaterialRegistrado(
        string nombre,
        uint256 cantidad,
        uint256 stockMinimo
    );


    event InventarioActualizado(
        string nombre,
        uint256 nuevaCantidad
    );

    event NFTAsociado(
        uint256 indexed idServicio,
        uint256 indexed nftId
    );


    // ============================================================
    // MODIFIERS
    // ============================================================

    modifier soloRobot() {

        require(
            msg.sender == robotWallet,
            "Solo la wallet del robot puede ejecutar esta funcion."
        );

        _;
    }


    // ============================================================
    // CONSTRUCTOR
    // ============================================================

    constructor(address direccionRobotToken) {

        require(
            direccionRobotToken != address(0),
            "Token invalido."
        );

        robotWallet = msg.sender;
        robotToken = IERC20(direccionRobotToken);

    }


    // ============================================================
    // SERVICIOS
    // ============================================================

    function crearServicio(
        address cliente,
        string memory nombreServicio,
        string memory descripcion
    )
        public
        soloRobot
        returns(uint256)
    {

        require(
            cliente != address(0),
            "Cliente invalido."
        );

        require(
            bytes(nombreServicio).length > 0,
            "Nombre del servicio vacio."
        );


        uint256 idCreado = siguienteServicio;


        servicios[idCreado] = Servicio({
            idServicio: idCreado,
            estado: EstadoServicio.Pendiente,
            pagado: false,
            cliente: cliente,
            nombreServicio: nombreServicio,
            descripcion: descripcion,
            fechaCreacion: block.timestamp,
            nftId: 0
        });


        serviciosPorCliente[cliente].push(idCreado);


        emit EstadoServicioActualizado(
            idCreado,
            cliente,
            EstadoServicio.Pendiente
        );


        siguienteServicio++;


        return idCreado;
    }


    // ============================================================
    // ACTUALIZAR ESTADO DEL SERVICIO
    // ============================================================

    function actualizarEstadoServicio(
        uint256 idServicio,
        EstadoServicio nuevoEstado
    )
        public
        soloRobot
    {

        require(
            idServicio > 0 &&
            idServicio < siguienteServicio,
            "El servicio no existe."
        );


        servicios[idServicio].estado = nuevoEstado;


        address cliente =
            servicios[idServicio].cliente;

        emit EstadoServicioActualizado(
            idServicio,
            cliente,
            nuevoEstado
        );
    }

    function asociarNFTServicio(
        uint256 idServicio,
        uint256 nftId
    )
        public
        soloRobot
    {
        require(
            idServicio > 0 && idServicio < siguienteServicio,
            "El servicio no existe."
        );

        require(
            nftId > 0,
            "El NFT debe tener un identificador valido."
        );

        require(
            servicios[idServicio].nftId == 0,
            "El servicio ya tiene un NFT asociado."
        );

        servicios[idServicio].nftId = nftId;

        emit NFTAsociado(
            idServicio,
            nftId
        );

    }


    // ============================================================
    // REGISTRAR INGRESO
    // ============================================================

    function registrarIngresoServicio(
        uint256 idServicio,
        uint256 monto,
        string memory descripcion
    )
        public
        soloRobot
    {

        require(
            idServicio > 0 &&
            idServicio < siguienteServicio,
            "El servicio no existe."
        );

        require(
            monto > 0,
            "Monto invalido."
        );


        require(
            !servicios[idServicio].pagado,
            "El servicio ya fue pagado."
        );


        address cliente =
            servicios[idServicio].cliente;


        // ========================================
        // ACTUALIZAR CONTABILIDAD
        // ========================================

        patrimonioRobot += monto;
        ingresosTotales += monto;
        servicios[idServicio].pagado = true;


        // ========================================
        // CREAR MOVIMIENTO
        // ========================================

        uint256 idMovimiento =
            siguienteMovimiento;


        movimientos[idMovimiento] = Movimiento({
            idMovimiento: idMovimiento,
            idServicio: idServicio,
            tipo: TipoMovimiento.Ingreso,
            estado: EstadoMovimiento.Confirmado,
            monto: monto,
            categoria: CategoriaMovimiento.Servicio,
            descripcion: descripcion,
            contraparte: cliente,
            timestamp: block.timestamp,
            nftId: 0
        });


        movimientosPorServicio[idServicio]
            .push(idMovimiento);


        // ========================================
        // EVENTS
        // ========================================

        emit IngresoRegistrado(
            idMovimiento,
            idServicio,
            monto,
            cliente
        );


        emit PatrimonioActualizado(
            patrimonioRobot
        );


        siguienteMovimiento++;
    }


    // ============================================================
    // REGISTRAR GASTO
    // ============================================================

    function registrarGastoServicio(
        uint256 idServicio,
        uint256 monto,
        CategoriaMovimiento categoria,
        string memory descripcion,
        address proveedor
    )
        public
        soloRobot
    {

        // ========================================
        // VALIDACIONES
        // ========================================

        require(
            idServicio > 0 &&
            idServicio < siguienteServicio,
            "El servicio no existe."
        );


        require(
            monto > 0,
            "Monto invalido."
        );


        require(
            patrimonioRobot >= monto,
            "Fondos insuficientes."
        );


        require(
            proveedor != address(0),
            "Proveedor invalido."
        );

        require(
            robotToken.transferFrom(
                robotWallet,
                proveedor,
                monto
            ),
            "No se pudo pagar al proveedor."
        );


        // ========================================
        // ACTUALIZAR CONTABILIDAD
        // ========================================

        patrimonioRobot -= monto;

        gastosTotales += monto;


        // ========================================
        // CREAR MOVIMIENTO
        // ========================================

        uint256 idMovimiento =
            siguienteMovimiento;


        movimientos[idMovimiento] = Movimiento({
            idMovimiento: idMovimiento,
            idServicio: idServicio,
            tipo: TipoMovimiento.Gasto,
            estado: EstadoMovimiento.Confirmado,
            monto: monto,
            categoria: categoria,
            descripcion: descripcion,
            contraparte: proveedor,
            timestamp: block.timestamp,
            nftId: 0
        });


        movimientosPorServicio[idServicio]
            .push(idMovimiento);


        emit GastoRegistrado(
            idMovimiento,
            idServicio,
            monto,
            proveedor
        );


        emit PatrimonioActualizado(
            patrimonioRobot
        );


        siguienteMovimiento++;
    }


    // ============================================================
    // INVENTARIO
    // ============================================================

    function agregarMaterial(
        string memory nombre,
        uint256 cantidad,
        uint256 stockMinimo,
        uint256 costoUnitario,
        uint256 consumoPorServicio,
        address proveedor
    )
        public
        soloRobot
    {

        require(
            bytes(nombre).length > 0,
            "Nombre invalido."
        );


        require(
            costoUnitario > 0,
            "Costo invalido."
        );


        require(
            proveedor != address(0),
            "Proveedor invalido."
        );


        bytes32 clave =
            keccak256(
                abi.encodePacked(nombre)
            );


        // ========================================
        // COMPROBAR SI YA EXISTE
        // ========================================

        bool existe =
            bytes(inventario[clave].nombre).length > 0;


        if (!existe) {
            clavesMateriales.push(clave);
        }


        // ========================================
        // REGISTRAR / ACTUALIZAR
        // ========================================

        inventario[clave] = Material({
            nombre: nombre,
            cantidad: cantidad,
            stockMinimo: stockMinimo,
            costoUnitario: costoUnitario,
            consumoPorServicio: consumoPorServicio,
            proveedor: proveedor
        });


        emit MaterialRegistrado(
            nombre,
            cantidad,
            stockMinimo
        );
    }


    // ============================================================
    // CONSUMIR MATERIAL
    // ============================================================

    function actualizarCantidadMaterial(
        string memory nombre,
        uint256 cantidadUsada
    )
        public
        soloRobot
    {

        bytes32 clave =
            keccak256(
                abi.encodePacked(nombre)
            );


        require(
            bytes(inventario[clave].nombre).length > 0,
            "Material inexistente."
        );


        require(
            cantidadUsada > 0,
            "Cantidad invalida."
        );


        require(
            inventario[clave].cantidad >= cantidadUsada,
            "Stock insuficiente."
        );


        inventario[clave].cantidad -= cantidadUsada;


        emit InventarioActualizado(
            nombre,
            inventario[clave].cantidad
        );
    }

    function actualizarStock(
        string memory nombreMaterial,
        uint256 cantidad
    )
        public
        soloRobot
    {
        bytes32 clave =
            keccak256(abi.encodePacked(nombreMaterial));

        require(
            bytes(inventario[clave].nombre).length > 0,
            "El material no existe."
        );

        require(
            cantidad > 0,
            "La cantidad debe ser mayor que cero."
        );

        inventario[clave].cantidad += cantidad;
    }

    // ============================================================
    // PLANIDICAR COMPRA
    // ============================================================

    function planificarCompra(
        uint256 idServicio,
        string memory material,
        uint256 cantidad
    )
        public
        soloRobot
    {
        // Verificar que el servicio exista
        require(
            idServicio > 0 && idServicio < siguienteServicio,
            "El servicio no existe."
        );

        // Verificar que la cantidad sea válida
        require(
            cantidad > 0,
            "La cantidad debe ser mayor que cero."
        );

        // Registrar la compra autorizada
        emit CompraAutorizada(
            idServicio,
            material,
            cantidad
        );
    }

    // ============================================================
    // EVALUAR COMPRA
    // ============================================================

    function evaluarCompraMaterial(
        string memory nombre
    )
        public
        view
        returns(
            bool necesitaCompra,
            uint256 cantidadComprar,
            uint256 costoTotal
        )
    {

        bytes32 clave =
            keccak256(
                abi.encodePacked(nombre)
            );


        Material memory material =
            inventario[clave];


        require(
            bytes(material.nombre).length > 0,
            "Material inexistente."
        );


        if (
            material.cantidad >=
            material.stockMinimo
        ) {

            return (
                false,
                0,
                0
            );
        }


        cantidadComprar =
            material.stockMinimo -
            material.cantidad;


        costoTotal =
            cantidadComprar *
            material.costoUnitario;


        return (
            true,
            cantidadComprar,
            costoTotal
        );
    }

    function comprarMaterial(
        string memory nombre
    )
        public
        soloRobot
    {
        // ============================
        // GENERAR CLAVE
        // ============================

        bytes32 clave =
            keccak256(abi.encodePacked(nombre));

        // ============================
        // OBTENER MATERIAL
        // ============================

        Material memory material =
            inventario[clave];

        // ============================
        // VERIFICAR EXISTENCIA
        // ============================

        require(
            bytes(material.nombre).length > 0,
            "Material inexistente."
        );

        // ============================
        // VERIFICAR NECESIDAD
        // ============================

        require(
            material.cantidad < material.stockMinimo,
            "El material no necesita reposicion."
        );

        // ============================
        // CALCULAR COMPRA
        // ============================

        uint256 cantidadComprar =
            material.stockMinimo - material.cantidad;

        uint256 costoTotal =
            cantidadComprar * material.costoUnitario;

        // ============================
        // VERIFICAR PATRIMONIO
        // ============================

        require(
            patrimonioRobot >= costoTotal,
            "Patrimonio insuficiente."
        );

        require(
            robotToken.transferFrom(
                robotWallet,
                material.proveedor,
                costoTotal
            ),
            "No se pudo pagar al proveedor."
        );

        // ============================
        // ACTUALIZAR FINANZAS
        // ============================

        patrimonioRobot -= costoTotal;

        gastosTotales += costoTotal;

        // ============================
        // REGISTRAR MOVIMIENTO
        // ============================

        uint256 idMovimiento =
            siguienteMovimiento;

        movimientos[idMovimiento] = Movimiento({
            idMovimiento: idMovimiento,
            idServicio: 0,
            tipo: TipoMovimiento.Gasto,
            estado: EstadoMovimiento.Confirmado,
            categoria: CategoriaMovimiento.Materiales,
            monto: costoTotal,
            descripcion: string(
                abi.encodePacked(
                    "Compra automatica de ",
                    material.nombre
                )
            ),
            contraparte: material.proveedor,
            timestamp: block.timestamp,
            nftId: 0
        });

        // ============================
        // ACTUALIZAR INVENTARIO
        // ============================

        inventario[clave].cantidad +=
            cantidadComprar;

        emit InventarioActualizado(
            material.nombre,
            inventario[clave].cantidad
        );

        // ============================
        // EVENTOS
        // ============================

        emit GastoRegistrado(
            idMovimiento,
            0,
            costoTotal,
            material.proveedor
        );

        emit PatrimonioActualizado(
            patrimonioRobot
        );

        // ============================
        // SIGUIENTE MOVIMIENTO
        // ============================

        siguienteMovimiento++;
    }


    // ============================================================
    // AUTORIZAR COMPRA AUTOMÁTICA
    // ============================================================

    function autorizarCompraMaterial(
        uint256 idServicio,
        string memory nombre
    )
        public
        soloRobot
    {
        (
            bool necesitaCompra,
            uint256 cantidadComprar,
            uint256 costoTotal
        ) =
            evaluarCompraMaterial(nombre);


        // ========================================
        // NO ES NECESARIO COMPRAR
        // ========================================

        if (!necesitaCompra) {
            return;
        }

        require(
            idServicio > 0 && idServicio < siguienteServicio,
            "El servicio no existe."
        );


        // ========================================
        // VERIFICAR FONDOS
        // ========================================

        require(
            patrimonioRobot >= costoTotal,
            "Fondos insuficientes para la compra."
        );


        emit CompraAutorizada(
            idServicio,
            nombre,
            cantidadComprar
        );
    }


    // ============================================================
    // PLANIFICACIÓN DE COMPRAS
    // ============================================================

    function planificarCompras()
        public
        view
        returns(
            string[] memory nombres,
            uint256[] memory cantidades,
            uint256[] memory costos
        )
    {

        // ========================================
        // PRIMER RECORRIDO
        // CONTAR MATERIALES QUE NECESITAN COMPRA
        // ========================================

        uint256 totalNecesarios = 0;


        for (
            uint256 i = 0;
            i < clavesMateriales.length;
            i++
        ) {

            Material memory material =
                inventario[clavesMateriales[i]];


            uint256 demandaFutura =
                calcularDemandaMaterial(
                    material.consumoPorServicio
                );


            uint256 cantidadNecesaria =
                demandaFutura +
                material.stockMinimo;


            if (
                material.cantidad <
                cantidadNecesaria
            ) {

                totalNecesarios++;

            }
        }


        // ========================================
        // CREAR ARRAYS DE RESULTADO
        // ========================================

        nombres =
            new string[](totalNecesarios);

        cantidades =
            new uint256[](totalNecesarios);

        costos =
            new uint256[](totalNecesarios);


        // ========================================
        // SEGUNDO RECORRIDO
        // GENERAR PLAN
        // ========================================

        uint256 posicion = 0;


        for (
            uint256 i = 0;
            i < clavesMateriales.length;
            i++
        ) {

            Material memory material =
                inventario[clavesMateriales[i]];


            uint256 demandaFutura =
                calcularDemandaMaterial(
                    material.consumoPorServicio
                );


            uint256 cantidadNecesaria =
                demandaFutura +
                material.stockMinimo;


            if (
                material.cantidad <
                cantidadNecesaria
            ) {

                uint256 cantidadComprar =
                    cantidadNecesaria -
                    material.cantidad;


                uint256 costoTotal =
                    cantidadComprar *
                    material.costoUnitario;


                nombres[posicion] =
                    material.nombre;

                cantidades[posicion] =
                    cantidadComprar;

                costos[posicion] =
                    costoTotal;


                posicion++;
            }
        }


        return (
            nombres,
            cantidades,
            costos
        );
    }


    // ============================================================
    // CALCULAR DEMANDA FUTURA
    // ============================================================

    function calcularDemandaMaterial(
        uint256 consumoPorServicio
    )
        public
        view
        returns(uint256)
    {

        uint256 serviciosPendientes = 0;


        for (
            uint256 i = 1;
            i < siguienteServicio;
            i++
        ) {

            if (
                servicios[i].estado ==
                EstadoServicio.Pendiente ||
                servicios[i].estado ==
                EstadoServicio.EnProceso
            ) {

                serviciosPendientes++;
            }
        }


        return
            serviciosPendientes *
            consumoPorServicio;
    }


    // ============================================================
    // CONSULTAS FINANCIERAS
    // ============================================================

    function obtenerPatrimonio()
        public
        view
        returns(uint256)
    {
        return patrimonioRobot;
    }


    function obtenerBalance()
        public
        view
        returns(
            uint256 ingresos,
            uint256 gastos,
            uint256 patrimonio
        )
    {

        return (
            ingresosTotales,
            gastosTotales,
            patrimonioRobot
        );
    }


    // ============================================================
    // CONSULTAR SERVICIO
    // ============================================================

    function obtenerServicio(
        uint256 idServicio
    )
        public
        view
        returns(Servicio memory)
    {

        require(
            idServicio > 0 &&
            idServicio < siguienteServicio,
            "El servicio no existe."
        );


        return servicios[idServicio];
    }


    // ============================================================
    // CONSULTAR MOVIMIENTO
    // ============================================================

    function obtenerMovimiento(
        uint256 idMovimiento
    )
        public
        view
        returns(Movimiento memory)
    {

        require(
            idMovimiento > 0 &&
            idMovimiento < siguienteMovimiento,
            "El movimiento no existe."
        );


        return movimientos[idMovimiento];
    }

    function obtenerUltimoMovimiento()
        public
        view
        returns(Movimiento memory)
    {
        require(
            siguienteMovimiento > 1,
            "No existen movimientos."
        );

        return movimientos[siguienteMovimiento - 1];
    }


    // ============================================================
    // CONSULTAR MOVIMIENTOS DE SERVICIO
    // ============================================================

    function obtenerMovimientosServicio(
        uint256 idServicio
    )
        public
        view
        returns(uint256[] memory)
    {

        require(
            idServicio > 0 &&
            idServicio < siguienteServicio,
            "El servicio no existe."
        );


        return movimientosPorServicio[idServicio];
    }


    // ============================================================
    // CONSULTAR SERVICIOS DEL CLIENTE
    // ============================================================

    function obtenerServiciosCliente(
        address cliente
    )
        public
        view
        returns(uint256[] memory)
    {

        require(
            cliente != address(0),
            "Cliente invalido."
        );


        return serviciosPorCliente[cliente];
    }


    // ============================================================
    // CONSULTAR MATERIAL
    // ============================================================

    function obtenerMaterial(
        string memory nombre
    )
        public
        view
        returns(Material memory)
    {

        bytes32 clave =
            keccak256(
                abi.encodePacked(nombre)
            );


        require(
            bytes(inventario[clave].nombre).length > 0,
            "Material inexistente."
        );


        return inventario[clave];
    }


    // ============================================================
    // CAMBIAR WALLET DEL ROBOT
    // ============================================================

    function cambiarWalletRobot(
        address nuevaWallet
    )
        public
        soloRobot
    {

        require(
            nuevaWallet != address(0),
            "Wallet invalida."
        );


        robotWallet = nuevaWallet;
    }


    // ============================================================
    // GENERAR ID DE NFT
    // ============================================================
    //
    // IMPORTANTE:
    // Esta función NO crea todavía el NFT.
    // El NFT real estará en RobotNFT.sol.
    //
    // Aquí solamente reservamos un identificador para
    // mantener la relación entre el servicio y el NFT.
    // ============================================================

    function reservarNFT(
        uint256 idServicio,
        address propietario
    )
        public
        soloRobot
        returns(uint256)
    {

        require(
            idServicio > 0 &&
            idServicio < siguienteServicio,
            "El servicio no existe."
        );


        require(
            servicios[idServicio].estado ==
            EstadoServicio.Finalizado,
            "El servicio no esta finalizado."
        );


        require(
            propietario != address(0),
            "Propietario invalido."
        );


        uint256 nftId = siguienteNFT;


        emit NFTEmitido(
            idServicio,
            nftId,
            propietario
        );


        siguienteNFT++;


        return nftId;
    }
}
